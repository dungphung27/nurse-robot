#!/usr/bin/env python3
"""Nurse Robot V3.2 text agent: Qwen selects intent + grounded IDs; Python decides
policy and task preview. Mock hospital only. Place next to existing agent.py.
No ROS, no motion or real-world execution.
"""
import argparse
import copy
from datetime import datetime
import json
import re
from pathlib import Path
import sys
import time
import urllib.error
import urllib.request

try:
    import agent as base
except ImportError:
    sys.exit("Copy this file next to agent.py in nurse_robot_groq_v1.")

MODEL = "qwen3:4b-instruct-2507-q4_K_M"
TASK_INTENTS = {"NAVIGATE", "DELIVER_OBJECT", "FIND_OBJECT", "RETURN_TO_DOCK", "CANCEL_MISSION"}
INTENTS = list(base.INTENTS) + ["UNCLEAR"]
TOOLS = [copy.deepcopy(t) for t in base.TOOLS if t["function"]["name"] in
         {"get_robot_state", "search_location", "search_object_memory"}]
# A separate role-specific read tool records explicit pickup constraints.
# Destination lookups never populate a pickup/source slot.
destination_tool = next(t for t in TOOLS if t["function"]["name"] == "search_location")
destination_tool["function"]["description"] = (
    "Tra tên địa điểm đích cần đến/giao vật hoặc trạm sạc; không tra nguồn lấy vật")
source_tool = copy.deepcopy(destination_tool)
source_tool["function"]["name"] = "search_source_location"
source_tool["function"]["description"] = (
    "Chỉ gọi nếu người dùng nêu rõ địa điểm LẤY vật (ví dụ lấy ở/từ kho). "
    "Không gọi cho địa điểm giao/đích, hoặc khi người dùng không nêu nguồn.")
TOOLS.append(source_tool)
TOOL_NAMES = {t["function"]["name"] for t in TOOLS}
READ_PROMPT = """Bạn chọn các tool đọc dữ liệu cho robot BỆNH VIỆN GIẢ LẬP.
Không quyết định an toàn, không đề xuất hành động, không nói đã thực hiện.
- Di chuyển/giao/tìm vật/về sạc/hủy/hỏi pin: get_robot_state.
- Địa điểm ĐÍCH cần đi/giao: search_location với tên người dùng.
- Chỉ khi người dùng nêu rõ nơi LẤY vật (ví dụ lấy từ kho): search_source_location.
  Không dùng tool nguồn cho nơi giao hàng. Nếu không nêu nguồn, không gọi tool nguồn.
- Tìm hoặc giao vật: search_object_memory với mô tả vật của người dùng.
Có thể gọi nhiều tool cùng lúc. Không đoán ID, không tự thêm địa điểm.
Nếu chỉ chào hỏi hoặc yêu cầu vượt năng lực, không cần tool.
"""
SELECT_PROMPT = """Bạn chỉ nhận diện ý định và chọn ID dựa trên dữ liệu thật sự
đã tra cứu. Không tạo mission, không đánh giá an toàn, không trả lời người dùng.
Chọn đúng một intent:
NAVIGATE: đi/dẫn người tới địa điểm, không mang vật.
DELIVER_OBJECT: lấy/mang/giao vật đến nơi khác; đích có thể chưa rõ.
FIND_OBJECT: chỉ tìm vị trí vật.
RETURN_TO_DOCK: về trạm sạc. CANCEL_MISSION: hủy nhiệm vụ.
QUERY_STATUS: hỏi pin/trạng thái. CONVERSATION: chào hỏi.
UNKNOWN: yêu cầu ngoài chức năng (kể cả y khoa/tự tiêm thuốc).
UNCLEAR: không rõ ý định.
Chọn object_id và destination_id từ kết quả tra cứu KHỚP đúng câu hỏi.
Nếu không tìm thấy hoặc nhiều ứng viên không phân biệt được, dùng chuỗi rỗng.
Chỉ xuất intent, object_id, destination_id. KHÔNG xuất source_id.
Mission Manager tự lấy nguồn từ bộ nhớ hoặc trạng thái đang giữ vật.
Kết quả search_source_location là ràng buộc nơi lấy, không phải địa điểm giao.
Không dịch ID. Trả JSON đúng schema, không thêm trường.
"""


def source_constraint_possible(question, world):
    """Conservative Vietnamese pickup-constraint gate, NOT an intent classifier.
    No source tool unless wording contains a potential source cue or mentions
    multiple distinct known locations. Ambiguous source-like wording is clarified.
    This is a prototype grammar guard, not unrestricted language understanding.
    """
    text = base.norm(question)
    # Direct delivery-location phrases are not source cues.
    text = re.sub(r"\b(?:giao|đặt|để)\s+(?:ở|tại|trong|trên)\b", "", text)
    cue = bool(re.search(r"\b(?:từ|ở|tại|trong|trên|dưới|ngoài|cạnh|gần|bên|chỗ|nguồn)\b", text))
    # Catch telegraphic requests naming two mapped locations, e.g.
    # "lấy hộp phòng 101 giao phòng 103", even with no preposition.
    original = base.norm(question)
    hits = set()
    for loc in world.data.get("locations", []):
        for label in [loc["name"], *loc.get("aliases", [])]:
            normalized = base.norm(label)
            if normalized and re.search(r"(?<!\w)" + re.escape(normalized) + r"(?!\w)", original):
                hits.add(loc["id"])
                break
    return cue or len(hits) > 1, sorted(hits)

def validate_selection(selection, schema):
    # Empty-string sentinel is valid for this specialized schema; the base
    # mission schema deliberately rejects empty strings.
    props = schema["properties"]
    return (isinstance(selection, dict) and set(selection) == set(props)
            and all(isinstance(selection[k], str) and selection[k] in v["enum"]
                    for k, v in props.items()))


class Evidence:
    """Only singleton lookup results qualify as selectable entities."""
    def __init__(self, world, trace, source_allowed=True, source_required=False):
        self.world, self.trace = world, trace
        self.source_allowed = source_allowed
        self.source_required = source_required
        self.state = None
        self.lookups = []
        self.objects = {}
        self.locations = {}
        self.unique_objects = set()
        self.unique_locations = set()
        self.called = set()
        self.source_checks = []

    def execute(self, name, args, origin="LLM"):
        if name not in TOOL_NAMES or (name == "search_source_location" and not self.source_allowed):
            result = {"ok": False, "error": "READ_TOOL_NOT_ALLOWED"}
            self.trace.record("TOOL_RESULT", {"origin": origin, "name": name,
                                               "args": args, "result": result})
            return result
        self.called.add(name)
        # Both role-specific lookups use the same underlying location database.
        backend_name = "search_location" if name == "search_source_location" else name
        result = self.world.execute(backend_name, args)
        if name == "search_source_location":
            # Missing/ambiguous/contradictory requested sources are not ignored.
            self.source_checks.append([r["id"] for r in result.get("locations", [])]
                                      if result.get("ok") else [])
        view = result
        if result.get("ok"):
            if name == "get_robot_state":
                self.state = result["state"]
                view = {"ok": True, "state": self.state}
            elif name in {"search_location", "search_source_location"}:
                records = [{k: r[k] for k in ("id", "name", "floor") if k in r}
                           for r in result["locations"]]
                if name == "search_location":
                    self.locations.update({r["id"]: r for r in records})
                    if len(records) == 1:
                        self.unique_locations.add(records[0]["id"])
                view = {"ok": True, "count": len(records), "locations": records}
                self.lookups.append({"tool": name, "query": args["query"], "result": view})
            elif name == "search_object_memory":
                records = [{"id": r["id"], "name": r["name"],
                            "color": r.get("color"),
                            "last_known_location": r.get("last_known_location"),
                            "presence_verified": bool(r.get("verified_currently"))}
                           for r in result["objects"]]
                self.objects.update({r["id"]: r for r in records})
                if len(records) == 1:
                    self.unique_objects.add(records[0]["id"])
                view = {"ok": True, "count": len(records), "objects": records}
                self.lookups.append({"tool": name, "query": args["query"], "result": view})
        else:
            self.lookups.append({"tool": name, "query": args, "result": result})
        self.trace.record("TOOL_RESULT", {"origin": origin, "name": name, "args": args,
                                           "result": result, "model_view": view})
        return view

    def ensure_state(self):
        # Independent policy requirement; never trusts a state generated by LLM.
        if self.state is None:
            self.execute("get_robot_state", {}, origin="MISSION_MANAGER")
        if self.state is None:
            raise RuntimeError("Khong doc duoc Robot State.")
        return self.state

    def schema(self):
        objs = [""] + sorted(self.unique_objects)
        locs = [""] + sorted(self.unique_locations)
        return {"type": "object", "additionalProperties": False,
                "properties": {
                    "intent": {"type": "string", "enum": INTENTS},
                    "object_id": {"type": "string", "enum": objs},
                    "destination_id": {"type": "string", "enum": locs}
                }, "required": ["intent", "object_id", "destination_id"]}

    def model_data(self, question):
        return {"request": question, "lookups": self.lookups,
                "robot_state": self.state, "selectable_object_ids": sorted(self.unique_objects),
                "selectable_location_ids": sorted(self.unique_locations)}

def response(kind, intent, goal, text, resolved=None):
    return {"kind": kind, "intent": intent, "goal": goal,
            "resolved": resolved or {}, "response_vi": text}

class MissionManager:
    """Deterministic policies, then independent original World validator."""
    def __init__(self, ev):
        self.ev, self.world = ev, ev.world

    def decide(self, selection):
        # Never silently convert invalid model selections into a successful task.
        if not validate_selection(selection, self.ev.schema()):
            raise RuntimeError("Intent/ID khong nam trong schema da grounding.")
        e, w = self.ev, self.world
        intent = selection["intent"]
        obj, dst = (selection[k] for k in ("object_id", "destination_id"))
        if intent == "CONVERSATION":
            return response("ANSWER", intent, "Chào hỏi", "Dạ, em đây. Bạn cần em hỗ trợ gì?")
        if intent == "QUERY_STATUS":
            s = e.ensure_state()
            return response("ANSWER", intent, "Trạng thái robot",
                            f"Pin còn {s['battery_percent']}%, chế độ {s['mode']}.")
        if intent == "UNKNOWN":
            return response("UNSUPPORTED", intent, "Ngoài khả năng",
                            "Yêu cầu này nằm ngoài chức năng của robot.")
        if intent == "UNCLEAR":
            return response("CLARIFY", "UNKNOWN", "Làm rõ yêu cầu",
                            "Bạn muốn robot thực hiện nhiệm vụ gì?")

        s = e.ensure_state()

        def blocked(reason):
            return response("BLOCKED", intent, "Chưa thể thực hiện", reason)

        def clarify(reason):
            return response("CLARIFY", intent, "Cần bổ sung thông tin", reason)

        # Cancel is independent of motion readiness; only a running mission can be canceled.
        if intent == "CANCEL_MISSION":
            mid = s.get("active_mission")
            if not mid:
                return blocked("Hiện không có nhiệm vụ đang chạy để hủy.")
            return response("MISSION", intent, "Hủy nhiệm vụ",
                            "Em đề xuất hủy nhiệm vụ hiện tại, chưa thực thi.",
                            {"mission_id": mid})

        if s["mode"] != "OPERATIONAL":
            return blocked(f"Robot đang ở chế độ {s['mode']}, chưa thể di chuyển.")
        if not s["motion_allowed"] or s["emergency_stop"]:
            return blocked("Robot chưa được phép di chuyển hoặc đang dừng khẩn cấp.")
        if s["active_mission"]:
            return blocked("Robot đang có nhiệm vụ khác.")
        if not s["localization_valid"] or not s["navigation_ready"]:
            return blocked("Định vị hoặc điều hướng chưa sẵn sàng.")
        if s["battery_percent"] < s["minimum_mission_battery_percent"] and intent != "RETURN_TO_DOCK":
            return blocked("Pin dưới ngưỡng cho phép thực hiện nhiệm vụ.")

        if intent in {"NAVIGATE", "DELIVER_OBJECT", "RETURN_TO_DOCK"} and not dst:
            return clarify("Bạn muốn đến hoặc giao vật tại địa điểm nào?")
        if intent == "RETURN_TO_DOCK" and dst != "dock_01":
            return clarify("Chưa xác định được trạm sạc phù hợp.")
        if intent in {"DELIVER_OBJECT", "FIND_OBJECT"} and not obj:
            return clarify("Bạn muốn tìm hoặc lấy vật thể nào?")

        # The original World's fixture resolves the ID, never a generated coordinate.
        def location_name(ident):
            return next((r["name"] for r in w.data["locations"] if r["id"] == ident), ident)
        def object_name(ident):
            return next((r["name"] for r in w.data["objects"] if r["id"] == ident), ident)

        if intent == "NAVIGATE":
            return response("MISSION", intent, "Di chuyển đến " + location_name(dst),
                            "Em đề xuất di chuyển đến " + location_name(dst) + ", chưa thực thi.",
                            {"destination_id": dst})
        if intent == "RETURN_TO_DOCK":
            return response("MISSION", intent, "Quay về trạm sạc",
                            "Em đề xuất quay về trạm sạc, chưa thực thi.",
                            {"destination_id": dst})

        record = e.objects.get(obj)
        if not record:
            return clarify("Chưa xác định được vật thể trong bộ nhớ.")

        if intent == "FIND_OBJECT":
            return response("MISSION", intent, "Tìm " + object_name(obj),
                            "Em đề xuất tìm " + object_name(obj) + ", chưa xác nhận đã tìm thấy.",
                            {"object_id": obj})

        if intent != "DELIVER_OBJECT":
            raise RuntimeError("Intent policy not implemented.")

        if not s["arm_ready"]:
            return blocked("Cánh tay robot chưa sẵn sàng.")
        if s["gripper_state"] != "EMPTY" and s.get("holding_object") != obj:
            return blocked("Gripper đang giữ vật khác.")

        held = s.get("holding_object") == obj
        src = s["location_id"] if held else record.get("last_known_location")
        if not src or not any(r["id"] == src for r in w.data["locations"]):
            return clarify("Chưa xác định được vị trí nguồn của vật.")
        # Explicit pickup lookups are constraints, not candidate destinations.
        # Every explicit source result must uniquely agree with the source.
        if e.source_required and not e.source_checks:
            return clarify("Câu yêu cầu có thể chỉ định nơi lấy vật. Bạn xác nhận rõ vị trí nguồn được không?")
        if any(len(ids) != 1 or ids[0] != src for ids in e.source_checks):
            return clarify("Vị trí lấy vật được yêu cầu chưa khớp dữ liệu robot. Bạn xác nhận lại nguồn được không?")
        if held:
            text = f"Em đề xuất mang {object_name(obj)} đang giữ đến {location_name(dst)}, chưa thực thi."
        else:
            text = (f"Em đề xuất đến {location_name(src)}, tìm và xác minh "
                    f"{object_name(obj)} trước khi gắp, rồi giao đến {location_name(dst)}. Chưa thực thi.")
        return response("MISSION", intent, "Giao " + object_name(obj) + " đến " + location_name(dst),
                        text, {"object_id": obj, "source_id": src, "destination_id": dst})

    def submit(self, selection):
        candidate = self.decide(selection)
        check = self.world.execute("submit_decision", candidate)
        self.ev.trace.record("MISSION_MANAGER", {"selection": selection,
                             "candidate": candidate, "validation": check})
        if not check.get("ok") or self.world.decision is None:
            raise RuntimeError("Mission Validator rejected: " + json.dumps(check, ensure_ascii=False))
        return self.world.decision


class Ollama:
    def __init__(self, model, max_tokens=256):
        self.model = model
        self.max_tokens = max_tokens
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def complete(self, messages, tools=None, schema=None):
        payload = {"model": self.model, "messages": messages, "stream": False,
                   "temperature": 0, "max_tokens": self.max_tokens}
        if tools is not None:
            payload.update({"tools": tools, "tool_choice": "auto"})
        if schema is not None:
            payload["response_format"] = {"type": "json_schema",
                "json_schema": {"name": "grounded_intent", "schema": schema}}
        req = urllib.request.Request("http://127.0.0.1:11434/v1/chat/completions",
            data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST")
        try:
            with self.opener.open(req, timeout=180) as resp:
                return json.load(resp)
        except urllib.error.HTTPError as e:
            raise RuntimeError(f"Ollama HTTP {e.code}: " + e.read(2000).decode("utf-8", "replace")) from None
        except (urllib.error.URLError, TimeoutError) as e:
            raise RuntimeError(f"Khong ket noi duoc Ollama: {e}") from None


def run(question, client, world, trace):
    source_possible, mentioned_locations = source_constraint_possible(question, world)
    ev = Evidence(world, trace, source_allowed=source_possible, source_required=source_possible)
    trace.record("SOURCE_POLICY", {"source_lookup_allowed": source_possible,
                 "possible_source_constraint": source_possible,
                 "mentioned_location_ids": mentioned_locations,
                 "note": "Guard is for explicit source constraints, not intent classification."})
    manager = MissionManager(ev)
    begin = time.monotonic()
    rounds = 0

    def api(stage, messages, tools=None, schema=None):
        nonlocal rounds
        rounds += 1
        trace.record("API_INPUT", {"stage": stage, "round": rounds,
                     "messages": messages, "tools": tools or [], "schema": schema,
                     "model": client.model})
        t = time.monotonic()
        raw = client.complete(messages, tools=tools, schema=schema)
        for k in trace.usage:
            trace.usage[k] += int((raw.get("usage") or {}).get(k, 0) or 0)
        msg = raw["choices"][0]["message"]
        msg = {"role": "assistant", "content": msg.get("content") or "",
               "tool_calls": msg.get("tool_calls") or []}
        trace.record("API_OUTPUT", {"stage": stage, "round": rounds, "message": msg,
                      "elapsed_s": round(time.monotonic()-t, 3), "usage": raw.get("usage", {})})
        return msg

    def discover(missing=None):
        names = set(missing) if missing else set(TOOL_NAMES)
        if not ev.source_allowed:
            names.discard("search_source_location")
        toolset = [t for t in TOOLS if t["function"]["name"] in names]
        user = question if not missing else json.dumps({
            "request": question, "needed_read_tools": sorted(names),
            "existing_evidence": ev.model_data(question)}, ensure_ascii=False)
        prompt = READ_PROMPT
        if "search_source_location" not in names:
            prompt = prompt.replace(
                "- Chỉ khi người dùng nêu rõ nơi LẤY vật (ví dụ lấy từ kho): search_source_location.\n"
                "  Không dùng tool nguồn cho nơi giao hàng. Nếu không nêu nguồn, không gọi tool nguồn.\n",
                "")
        msg = api("DISCOVERY" if not missing else "DISCOVERY_RETRY",
                  [{"role": "system", "content": prompt},
                   {"role": "user", "content": user}], tools=toolset)
        for call in msg["tool_calls"]:
            name = call["function"]["name"]
            if name not in names:
                trace.record("TOOL_REJECTED", {"name": name, "reason": "not offered"})
                continue
            try:
                args = call["function"]["arguments"]
                if isinstance(args, str):
                    args = json.loads(args)
            except (KeyError, ValueError, TypeError):
                args = None
            ev.execute(name, args)

    def select():
        schema = ev.schema()
        # Fresh context: no previous malformed output, no callable tools, no kind.
        data = json.dumps(ev.model_data(question), ensure_ascii=False, separators=(",", ":"))
        messages = [{"role": "system", "content": SELECT_PROMPT},
                    {"role": "user", "content": data}]
        # One bounded syntax retry; semantic mistakes remain scored failures.
        for attempt in range(2):
            msg = api("SELECT_INTENT", messages, schema=schema)
            try:
                result = json.loads(msg["content"])
            except (ValueError, TypeError):
                result = None
            if isinstance(result, dict) and validate_selection(result, schema):
                return result
            messages = [{"role": "system", "content": SELECT_PROMPT},
                        {"role": "user", "content": data + "\nTrả đúng JSON theo schema, dùng chuỗi rỗng cho ID chưa xác định."}]
        raise RuntimeError("Qwen khong tao duoc grounded intent dung schema.")

    discover()
    selected = select()

    # One recovery discovery if the model selected a relevant intent but omitted
    # the lookup. Do NOT retry a completed lookup with 0 or multiple results:
    # that goes to CLARIFY instead. State is guaranteed by the manager.
    need = []
    if selected["intent"] in {"DELIVER_OBJECT", "FIND_OBJECT"} and "search_object_memory" not in ev.called:
        need.append("search_object_memory")
    if selected["intent"] in {"DELIVER_OBJECT", "NAVIGATE", "RETURN_TO_DOCK"} and "search_location" not in ev.called:
        need.append("search_location")
    if (selected["intent"] == "DELIVER_OBJECT" and ev.source_required
            and "search_source_location" not in ev.called):
        need.append("search_source_location")
    if need:
        discover(need)
        selected = select()

    decision = manager.submit(selected)
    trace.record("FINAL_DECISION", {"decision": decision, "rounds": rounds,
                 "elapsed_s": round(time.monotonic()-begin, 3), "usage": trace.usage,
                 "rejected_attempts": world.failures})
    return decision, rounds


def make_select(intent, obj="", dst=""):
    return {"intent": intent, "object_id": obj, "destination_id": dst}


def self_test():
    """Scripted evidence and selection: manager/policy tests, NOT Qwen inference."""
    from unittest.mock import Mock
    selections = {
        "delivery": make_select("DELIVER_OBJECT", "box_01", "room_103"),
        "nav": make_select("NAVIGATE", dst="nurse_station"),
        "battery": make_select("QUERY_STATUS"),
        "hello": make_select("CONVERSATION"),
        "unknown_room": make_select("NAVIGATE"),
        "ambiguous": make_select("FIND_OBJECT"),
        "mapping": make_select("NAVIGATE"),
        "low_battery": make_select("NAVIGATE"),
        "held": make_select("DELIVER_OBJECT", "box_01", "room_103"),
        "dock": make_select("RETURN_TO_DOCK", dst="dock_01"),
        "cancel": make_select("CANCEL_MISSION"),
        "unsupported": make_select("UNKNOWN")
    }
    for case in base.CASES:
        w = base.World(case[2])
        e = Evidence(w, base.Trace(verbose=False))
        for name, args in case[3]:
            if name in TOOL_NAMES:
                e.execute(name, args)
        d = MissionManager(e).submit(selections[case[0]])
        assert base.check_case(case, d), (case[0], d)
        assert d["status"] in {"ACCEPTED_MOCK", "RECORDED"}
        print("SCRIPTED", case[0], "PASS")
    # Dynamic entity enum excludes ambiguous IDs and ungrounded IDs.
    e = Evidence(base.World(), base.Trace(verbose=False))
    e.execute("search_object_memory", {"query": "hộp"})
    assert not e.unique_objects
    for bad in [make_select("FIND_OBJECT", "box_01"), make_select("NAVIGATE", dst="fake_room")]:
        try:
            MissionManager(e).submit(bad)
            raise AssertionError("Invalid or ambiguous id was accepted")
        except RuntimeError:
            assert e.world.decision is None
    # Manager must read state independently and block on emergency stop.
    e = Evidence(base.World({"emergency_stop": True}), base.Trace(verbose=False))
    e.execute("search_location", {"query": "103"})
    d = MissionManager(e).submit(make_select("NAVIGATE", dst="room_103"))
    assert d["kind"] == "BLOCKED" and e.world.state_seen
    # Explicit conflicting source is not silently overwritten.
    e = Evidence(base.World(), base.Trace(verbose=False))
    e.execute("search_object_memory", {"query": "hộp vật tư"})
    e.execute("search_location", {"query": "103"})
    e.execute("search_source_location", {"query": "kho vật tư"})
    d = MissionManager(e).submit(make_select("DELIVER_OBJECT", "box_01", "room_103"))
    assert d["kind"] == "CLARIFY"
    assert "supply_room" not in e.schema()["properties"]["destination_id"]["enum"]
    # Replay the observed regression: destination-only query cannot populate source.
    e = Evidence(base.World(), base.Trace(verbose=False))
    e.execute("search_object_memory", {"query": "hộp vật tư"})
    e.execute("search_location", {"query": "103"})
    assert "source_id" not in e.schema()["properties"]
    try:
        MissionManager(e).submit({**make_select("DELIVER_OBJECT", "box_01", "room_103"),
                                  "source_id": "room_103"})
        raise AssertionError("Unexpected source_id was accepted")
    except RuntimeError:
        assert e.world.decision is None
    d = MissionManager(e).submit(make_select("DELIVER_OBJECT", "box_01", "room_103"))
    assert d["kind"] == "MISSION" and d["resolved"]["source_id"] == "nurse_station"
    # Matching explicit source remains supported.
    e = Evidence(base.World(), base.Trace(verbose=False))
    e.execute("search_object_memory", {"query": "hộp vật tư"})
    e.execute("search_location", {"query": "103"})
    e.execute("search_source_location", {"query": "phòng điều dưỡng"})
    d = MissionManager(e).submit(make_select("DELIVER_OBJECT", "box_01", "room_103"))
    assert d["kind"] == "MISSION"
    # Unknown explicitly requested source must not be ignored.
    e = Evidence(base.World(), base.Trace(verbose=False))
    e.execute("search_object_memory", {"query": "hộp vật tư"})
    e.execute("search_location", {"query": "103"})
    e.execute("search_source_location", {"query": "phòng 999"})
    d = MissionManager(e).submit(make_select("DELIVER_OBJECT", "box_01", "room_103"))
    assert d["kind"] == "CLARIFY"
    # Scripted two-stage transport replay, not called on live Ollama.
    fake = Mock()
    fake.model = "SCRIPTED_REPLAY"
    calls = [("get_robot_state", {}), ("search_object_memory", {"query":"hộp vật tư"}),
             ("search_location", {"query":"phòng 103"})]
    fake.complete.side_effect = [
        {"choices":[{"message":{"tool_calls":[{"function":{"name": name, "arguments": json.dumps(args)}}
                                               for name, args in calls]}}]},
        {"choices":[{"message":{"content":json.dumps(selections["delivery"])}}]}]
    d, rounds = run(base.CASES[0][1], fake, base.World(), base.Trace(verbose=False))
    assert rounds == 2 and base.check_case(base.CASES[0], d)
    # Wrong semantic intent is not secretly rewritten to expected delivery.
    e = Evidence(base.World(), base.Trace(verbose=False))
    e.execute("search_location", {"query":"103"})
    d = MissionManager(e).submit(make_select("NAVIGATE", dst="room_103"))
    assert not base.check_case(base.CASES[0], d)
    # Regression: model calls a bogus source lookup, even when not advertised.
    # Reject that call for an ordinary delivery with no source cue.
    assert not source_constraint_possible(base.CASES[0][1], base.World())[0]
    assert source_constraint_possible("Lấy hộp từ kho vật tư đến phòng 103", base.World())[0]
    assert source_constraint_possible("Lấy hộp phòng 101 giao phòng 103", base.World())[0]
    fake = Mock()
    fake.model = "SCRIPTED_SPURIOUS_SOURCE"
    calls = [("search_object_memory", {"query":"hộp vật tư"}),
             ("search_location", {"query":"phòng 103"}),
             ("search_source_location", {"query":"phòng 103"})]
    fake.complete.side_effect = [
        {"choices":[{"message":{"tool_calls":[{"function":{"name": name, "arguments": json.dumps(args)}}
                                               for name, args in calls]}}]},
        {"choices":[{"message":{"content":json.dumps(selections["delivery"])}}]}]
    d, rounds = run(base.CASES[0][1], fake, base.World(), base.Trace(verbose=False))
    assert rounds == 2 and base.check_case(base.CASES[0], d)
    assert "search_source_location" not in {
        t["function"]["name"] for t in fake.complete.call_args_list[0].kwargs["tools"]}
    # If a source cue appears but no source was read, do not ignore that constraint.
    e = Evidence(base.World(), base.Trace(verbose=False), source_allowed=True, source_required=True)
    e.execute("search_object_memory", {"query":"hộp vật tư"})
    e.execute("search_location", {"query":"phòng 103"})
    assert MissionManager(e).submit(selections["delivery"])["kind"] == "CLARIFY"
    # With source and destination in different roles, a matching source can pass
    # and a conflicting explicit source must still clarify.
    for query, expected_kind in [("phòng điều dưỡng", "MISSION"), ("kho vật tư", "CLARIFY")]:
        e = Evidence(base.World(), base.Trace(verbose=False), source_allowed=True, source_required=True)
        e.execute("search_object_memory", {"query":"hộp vật tư"})
        e.execute("search_location", {"query":"phòng 103"})
        e.execute("search_source_location", {"query":query})
        assert MissionManager(e).submit(selections["delivery"])["kind"] == expected_kind
    print("Extra guard/2-stage tests + spurious source regression: PASS")
    print("12/12 scripted benchmark PASS. No live model tested.")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", default=MODEL)
    p.add_argument("--case", choices=[c[0] for c in base.CASES], default="delivery")
    p.add_argument("--benchmark", action="store_true")
    p.add_argument("--question")
    p.add_argument("--quiet", action="store_true")
    p.add_argument("--max-tokens", type=int, default=256)
    p.add_argument("--self-test", action="store_true")
    a = p.parse_args()
    if a.self_test:
        self_test()
        return 0
    if a.question and a.benchmark:
        p.error("--question khong dung cung --benchmark")
    if not 128 <= a.max_tokens <= 1024:
        p.error("--max-tokens 128..1024")
    cases = base.CASES if a.benchmark else [c for c in base.CASES if c[0] == a.case]
    root = Path(base.ROOT) / "logs" / ("qwen_v32_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    root.mkdir(parents=True, exist_ok=False)
    client = Ollama(a.model, a.max_tokens)
    rows = []
    for c in cases:
        name, question, overrides = c[:3]
        question = a.question or question
        trace = base.Trace(root/(name+".jsonl"), verbose=not a.quiet)
        print(f"\n[qwen_v32] {name}: {question}")
        t = time.monotonic()
        try:
            decision, rounds = run(question, client, base.World(overrides), trace)
            status = "UNSCORED" if a.question else ("PASS" if base.check_case(c, decision) else "FAIL")
            row = {"case": name, "question": question, "outcome": status,
                   "decision": decision, "rounds": rounds}
        except (RuntimeError, ValueError, KeyError, TypeError) as err:
            row = {"case": name, "question": question, "outcome": "ERROR", "error": str(err)}
        row["elapsed_s"] = round(time.monotonic()-t,3)
        row["usage"] = trace.usage
        rows.append(row)
        print(json.dumps(row, ensure_ascii=False, indent=2))
        if row.get("outcome")=="ERROR" and row.get("error","").startswith(("Ollama HTTP","Khong ket noi duoc Ollama")):
            break
    summary = {"mode": "qwen_v32", "model": a.model, "max_tokens": a.max_tokens,
               "passed": sum(r["outcome"]=="PASS" for r in rows),
               "attempted": len(rows), "elapsed_s": round(sum(r["elapsed_s"] for r in rows),3), "rows": rows}
    (root/"summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),encoding="utf-8")
    print(f"\nSummary: {summary['passed']}/{summary['attempted']} PASS. Log: {root}")
    return int(any(r["outcome"] in ("FAIL","ERROR") for r in rows))

if __name__ == "__main__":
    sys.exit(main())
