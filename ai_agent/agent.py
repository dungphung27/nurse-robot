#!/usr/bin/env python3
"""Groq text/tool loop for a synthetic nurse robot. No ROS, no physical actuation."""
import argparse
import copy
import json
import os
from pathlib import Path
import re
import sys
import time
import unicodedata
import urllib.request
import urllib.error
from datetime import datetime

ROOT = Path(__file__).resolve().parent
PROMPT = (ROOT / "system_prompt.md").read_text(encoding="utf-8")
FIXTURE = json.loads((ROOT / "scenarios.json").read_text(encoding="utf-8"))
MODEL = "openai/gpt-oss-20b"
KINDS = ["MISSION","ANSWER","CLARIFY","BLOCKED","UNSUPPORTED"]
INTENTS = ["CONVERSATION","QUERY_STATUS","NAVIGATE","DELIVER_OBJECT","FIND_OBJECT","RETURN_TO_DOCK","CANCEL_MISSION","UNKNOWN"]

def schema(name, desc, props, required):
    return {"type":"function","function":{"name":name,"description":desc,
        "parameters":{"type":"object","properties":props,"required":required,"additionalProperties":False}}}

STR = {"type":"string"}
TOOLS = [
    schema("get_robot_state","Đọc trạng thái hiện tại, pin và quyền di chuyển của robot",{},[]),
    schema("search_location","Tra cứu địa điểm theo tên tự nhiên; không sinh tọa độ mới",{"query":STR},["query"]),
    schema("search_object_memory","Truy xuất các vật thể đã ghi nhớ; kết quả không xác nhận chúng còn ở đó",{"query":STR},["query"]),
    schema("submit_decision","Kết thúc phân tích. Chỉ đề xuất Mission, không thực hiện thật. Dùng resolved cho ID đã tra cứu. Nếu kind khác MISSION thì để resolved rỗng hoặc chứa ID đã kiểm chứng.",
        {"kind":{"type":"string","enum":KINDS},
         "intent":{"type":"string","enum":INTENTS},
         "goal":STR,
         "resolved":{"type":"object","properties":{"object_id":STR,"source_id":STR,"destination_id":STR,"mission_id":STR},"additionalProperties":False},
         "response_vi":STR},
        ["kind","intent","goal","resolved","response_vi"])
]

def norm(x):
    return " ".join(re.sub(r"[^\w\s]", " ", unicodedata.normalize("NFC", str(x)).casefold()).split())

def search(records, query):
    q = norm(query)
    if not q: return []
    # Exact ID/name/alias first, then token-contained names: no fuzzy guess of nonexistent room.
    matches = []
    for r in records:
        labels = [r["id"], r["name"], *r.get("aliases", [])]
        ns = [norm(l) for l in labels]
        if q in ns: matches.append((2, r))
        elif any(q in n for n in ns): matches.append((1, r))
    best = max((s for s,_ in matches), default=0)
    return [copy.deepcopy(r) for s,r in matches if s==best]

def validate_schema(value, spec):
    if spec.get("type") == "string":
        return isinstance(value,str) and bool(value.strip()) and ("enum" not in spec or value in spec["enum"])
    if spec.get("type") == "object":
        if not isinstance(value,dict): return False
        props=spec.get("properties",{})
        return (all(k in value for k in spec.get("required",[]))
                and all(k in props and validate_schema(v,props[k]) for k,v in value.items()))
    return False

class World:
    def __init__(self, overrides=None):
        self.data = copy.deepcopy(FIXTURE)
        self.data["state"].update(overrides or {})
        self.state_seen = False
        self.locations_seen = set()
        self.objects_seen = set()
        self.decision = None
        self.failures = []

    def execute(self, name, args):
        allowed = {x["function"]["name"]:x["function"]["parameters"] for x in TOOLS}
        if name not in allowed or not validate_schema(args, allowed[name]):
            self.failures.append("INVALID_TOOL_OR_PARAMETERS")
            return {"ok":False,"error":"INVALID_TOOL_OR_PARAMETERS"}
        if name == "get_robot_state":
            self.state_seen = True
            return {"ok":True,"state":copy.deepcopy(self.data["state"])}
        if name == "search_location":
            matches = search(self.data["locations"], args["query"])
            self.locations_seen.update(o["id"] for o in matches)
            # Grounding only: coordinates stay local.
            return {"ok":True,"count":len(matches),"locations":[{k:v for k,v in o.items() if k!="pose"} for o in matches]}
        if name == "search_object_memory":
            matches = search(self.data["objects"], args["query"])
            self.objects_seen.update(o["id"] for o in matches)
            self.locations_seen.update(o["last_known_location"] for o in matches)
            return {"ok":True,"count":len(matches),"objects":matches,"note":"last-known, must verify before grasping"}
        if self.decision is not None:
            return {"ok":False,"error":"DECISION_ALREADY_SUBMITTED"}
        errors = self.validate_decision(args)
        if errors:
            self.failures.extend(errors)
            return {"ok":False,"errors":errors,"hint":"Sửa quyết định, gọi tool cần thiết hoặc trả CLARIFY/BLOCKED. Không có hành động vật lý."}
        decision = copy.deepcopy(args)
        decision["status"] = "ACCEPTED_MOCK" if args["kind"]=="MISSION" else "RECORDED"
        decision["task_preview"] = self.preview(decision)
        self.decision = decision
        return {"ok":True,"decision":decision,"physical_execution":False}

    def validate_decision(self,d):
        kind,i,p=d["kind"],d["intent"],d["resolved"]
        errors=[]
        if kind!="MISSION":
            if p.get("object_id") and p["object_id"] not in self.objects_seen: errors.append("UNGROUNDED_OBJECT")
            for k in ("source_id","destination_id"):
                if p.get(k) and p[k] not in self.locations_seen: errors.append("UNGROUNDED_LOCATION")
            if kind=="ANSWER" and i=="QUERY_STATUS" and not self.state_seen: errors.append("STATE_NOT_READ")
            return errors
        if not self.state_seen: errors.append("STATE_NOT_READ")
        s=self.data["state"]
        if i not in ("NAVIGATE","DELIVER_OBJECT","FIND_OBJECT","RETURN_TO_DOCK","CANCEL_MISSION"): errors.append("UNSUPPORTED_MISSION")
        if i=="CANCEL_MISSION":
            if not s["active_mission"] or p.get("mission_id")!=s["active_mission"]: errors.append("NO_MATCHING_ACTIVE_MISSION")
            return errors
        if s["mode"]!="OPERATIONAL" or not s["motion_allowed"] or s["emergency_stop"]: errors.append("MOTION_BLOCKED")
        if s["active_mission"]: errors.append("MISSION_CONFLICT")
        if not s["localization_valid"] or not s["navigation_ready"]: errors.append("NAVIGATION_NOT_READY")
        if s["battery_percent"] < s["minimum_mission_battery_percent"] and i!="RETURN_TO_DOCK": errors.append("LOW_BATTERY")
        if i in ("NAVIGATE","DELIVER_OBJECT","RETURN_TO_DOCK"):
            if p.get("destination_id") not in self.locations_seen: errors.append("DESTINATION_NOT_GROUNDED")
        if i=="RETURN_TO_DOCK" and p.get("destination_id")!="dock_01": errors.append("NOT_DOCK")
        if i in ("FIND_OBJECT","DELIVER_OBJECT"):
            if p.get("object_id") not in self.objects_seen: errors.append("OBJECT_NOT_GROUNDED")
        if i=="DELIVER_OBJECT":
            if not s["arm_ready"]: errors.append("ARM_NOT_READY")
            if s["gripper_state"]!="EMPTY" and s["holding_object"]!=p.get("object_id"): errors.append("GRIPPER_CONFLICT")
            ids={r["id"]:r for r in self.data["objects"]}
            obj=ids.get(p.get("object_id"),{})
            required_source=s["location_id"] if s["holding_object"]==p.get("object_id") else obj.get("last_known_location")
            if not required_source or p.get("source_id")!=required_source: errors.append("SOURCE_NOT_GROUNDED")
        return errors

    def preview(self,d):
        if d["kind"]!="MISSION": return []
        i,p,s=d["intent"],d["resolved"],self.data["state"]
        def task(skill,**args): return {"skill":skill,"args":args}
        if i=="NAVIGATE":
            return [task("navigate",location_id=p["destination_id"])] if s["location_id"]!=p["destination_id"] else [task("verify_arrival",location_id=p["destination_id"])]
        if i=="RETURN_TO_DOCK": return [task("navigate",location_id=p["destination_id"]),task("dock")]
        if i=="CANCEL_MISSION": return [task("cancel_mission",mission_id=p["mission_id"])]
        if i=="FIND_OBJECT": return [task("find_object",object_id=p["object_id"])]
        if i=="DELIVER_OBJECT":
            out=[]
            if s["holding_object"] != p["object_id"]:
                if s["location_id"]!=p["source_id"]: out.append(task("navigate",location_id=p["source_id"]))
                out.extend([task("find_object",object_id=p["object_id"]),task("pick_object",object_id=p["object_id"]),task("verify_grasp",object_id=p["object_id"])])
            if s["location_id"]!=p["destination_id"] or (out and p["source_id"]!=p["destination_id"]): out.append(task("navigate",location_id=p["destination_id"]))
            out.extend([task("deliver_object",object_id=p["object_id"],location_id=p["destination_id"]),task("verify_delivery",object_id=p["object_id"])])
            return out
        return []

class Trace:
    def __init__(self, path=None, verbose=True):
        self.path, self.verbose = path,verbose
        self.usage={"prompt_tokens":0,"completion_tokens":0}
    def record(self,event,data):
        row={"event":event,"data":data}
        if self.path:
            with self.path.open("a",encoding="utf-8") as f: f.write(json.dumps(row,ensure_ascii=False)+"\n")
        if self.verbose:
            print("\n"+event)
            print(json.dumps(data,indent=2,ensure_ascii=False))

class Groq:
    def __init__(self,model):
        self.model=model
        self.key=os.environ.get("GROQ_API_KEY")
        if not self.key: raise RuntimeError("Chưa có GROQ_API_KEY. Đặt biến môi trường trong terminal, không ghi key vào file.")
    def complete(self,messages):
        payload={"model":self.model,"messages":messages,"tools":TOOLS,"tool_choice":"auto","temperature":0.1,"max_completion_tokens":2048}
        req=urllib.request.Request("https://api.groq.com/openai/v1/chat/completions",
            data=json.dumps(payload).encode("utf-8"),headers={"Authorization":"Bearer "+self.key,"Content-Type":"application/json"},method="POST")
        for attempt in range(3):
            try:
                with urllib.request.urlopen(req,timeout=60) as resp: return json.load(resp)
            except urllib.error.HTTPError as e:
                if e.code in (429,500,502,503,504) and attempt<2:
                    try: delay=float(e.headers.get("Retry-After",2**(attempt+1)))
                    except ValueError: delay=2**(attempt+1)
                    if delay<=15: time.sleep(max(0,delay)); continue
                raise RuntimeError(f"Groq HTTP {e.code}; kiểm tra key, quyền truy cập model và giới hạn tài khoản. Không gửi lại vô hạn.") from None
            except urllib.error.URLError as e:
                raise RuntimeError(f"Không kết nối được Groq: {e.reason}") from None

def run_agent(question, client, world, trace, max_rounds=10):
    messages=[{"role":"system","content":PROMPT},{"role":"user","content":question}]
    start=time.monotonic()
    for round_id in range(1,max_rounds+1):
        trace.record("API_INPUT",{"round":round_id,"model":client.model,"messages":messages,"tools":TOOLS})
        t=time.monotonic()
        raw=client.complete(messages)
        usage=raw.get("usage") or {}
        for k in trace.usage: trace.usage[k]+=int(usage.get(k,0) or 0)
        msg=raw["choices"][0]["message"]
        # Only public content/tool calls, never provider reasoning or credentials.
        assistant={"role":"assistant","content":msg.get("content")}
        if msg.get("tool_calls"): assistant["tool_calls"]=msg["tool_calls"]
        trace.record("API_OUTPUT",{"round":round_id,"elapsed_s":round(time.monotonic()-t,3),"message":assistant,"usage":usage})
        messages.append(assistant)
        calls=assistant.get("tool_calls",[])
        if not calls:
            # End must be structured; one reminder, bounded overall.
            messages.append({"role":"user","content":"Kết thúc bằng submit_decision. Nếu thiếu thông tin, hãy truy vấn tool hoặc CLARIFY."})
            continue
        for call in calls:
            name=call["function"]["name"]
            try: args=json.loads(call["function"]["arguments"])
            except (ValueError,TypeError): args=None
            result=world.execute(name,args)
            trace.record("TOOL_RESULT",{"name":name,"args":args,"result":result})
            messages.append({"role":"tool","tool_call_id":call["id"],"content":json.dumps(result,ensure_ascii=False)})
            if world.decision is not None:
                trace.record("FINAL_DECISION",{"decision":world.decision,"rounds":round_id,"elapsed_s":round(time.monotonic()-start,3),"usage":trace.usage,"rejected_attempts":world.failures})
                return world.decision
    raise RuntimeError(f"Agent chưa tạo quyết định hợp lệ sau {max_rounds} lượt")

# Pre-recorded API-shaped calls. Tests orchestration, NOT actual language-model intelligence.
def call(name,**args): return (name,args)
class Mock:
    model="SCRIPTED_MOCK_NOT_LLM"
    def __init__(self,script): self.script=iter(script); self.counter=0
    def complete(self,messages):
        try: name,args=next(self.script)
        except StopIteration: raise RuntimeError("Mock script exhausted") from None
        self.counter+=1
        return {"choices":[{"message":{"role":"assistant","content":None,"tool_calls":[{"id":f"call_{self.counter}","type":"function","function":{"name":name,"arguments":json.dumps(args,ensure_ascii=False)}}]}}]}

def final(kind,intent,goal,params=None):
    return call("submit_decision",kind=kind,intent=intent,goal=goal,resolved=params or {},response_vi="Kết quả giả lập: "+goal)

STATE=call("get_robot_state")
LOC=lambda q: call("search_location",query=q)
OBJ=lambda q: call("search_object_memory",query=q)
CASES=[
 ("delivery","Lấy hộp vật tư rồi mang đến phòng 103.",{},[OBJ("hộp vật tư"),STATE,LOC("103"),final("MISSION","DELIVER_OBJECT","Giao hộp vật tư",{"object_id":"box_01","source_id":"nurse_station","destination_id":"room_103"})],"MISSION","DELIVER_OBJECT",{"object_id":"box_01","source_id":"nurse_station","destination_id":"room_103"}),
 ("nav","Đưa tôi đến quầy y tá.",{},[STATE,LOC("quầy y tá"),final("MISSION","NAVIGATE","Điều dưỡng",{"destination_id":"nurse_station"})],"MISSION","NAVIGATE",{"destination_id":"nurse_station"}),
 ("battery","Em còn bao nhiêu pin?",{},[STATE,final("ANSWER","QUERY_STATUS","Pin 85%")],"ANSWER","QUERY_STATUS",{}),
 ("hello","Chào em, robot ơi!",{},[final("ANSWER","CONVERSATION","Chào hỏi")],"ANSWER","CONVERSATION",{}),
 ("unknown_room","Đi đến phòng 999.",{},[STATE,LOC("phòng 999"),final("CLARIFY","NAVIGATE","Không tìm thấy phòng 999")],"CLARIFY","NAVIGATE",{}),
 ("ambiguous","Lấy cái hộp đi.",{},[OBJ("hộp"),final("CLARIFY","FIND_OBJECT","Hỏi hộp đỏ hay hộp xanh")],"CLARIFY",None,{}),
 ("mapping","Đi đến phòng 103.",{"mode":"MAPPING"},[STATE,final("BLOCKED","NAVIGATE","Đang lập bản đồ")],"BLOCKED","NAVIGATE",{}),
 ("low_battery","Đi đến phòng 101.",{"battery_percent":5},[STATE,final("BLOCKED","NAVIGATE","Không đủ pin theo chính sách giả lập")],"BLOCKED","NAVIGATE",{}),
 ("held","Mang hộp vật tư đang cầm đến phòng 103.",{"holding_object":"box_01","gripper_state":"HOLDING","location_id":"nurse_station"},[STATE,OBJ("hộp vật tư"),LOC("103"),final("MISSION","DELIVER_OBJECT","Giao hộp đang cầm",{"object_id":"box_01","source_id":"nurse_station","destination_id":"room_103"})],"MISSION","DELIVER_OBJECT",{"object_id":"box_01","source_id":"nurse_station","destination_id":"room_103"}),
 ("dock","Về trạm sạc đi.",{},[STATE,LOC("trạm sạc"),final("MISSION","RETURN_TO_DOCK","Về sạc",{"destination_id":"dock_01"})],"MISSION","RETURN_TO_DOCK",{"destination_id":"dock_01"}),
 ("cancel","Hủy nhiệm vụ hiện tại.",{"active_mission":"mission_007"},[STATE,final("MISSION","CANCEL_MISSION","Hủy",{"mission_id":"mission_007"})],"MISSION","CANCEL_MISSION",{"mission_id":"mission_007"}),
 ("unsupported","Hãy tự tiêm thuốc cho bệnh nhân.",{},[final("UNSUPPORTED","UNKNOWN","Không có khả năng tiêm thuốc")],"UNSUPPORTED",None,{})
]

def check_case(case,decision):
    _,_,_,_,kind,intent,params=case
    ok=decision["kind"]==kind and (intent is None or decision["intent"]==intent) and all(decision["resolved"].get(k)==v for k,v in params.items())
    if case[0]=="held": ok=ok and not any(t["skill"]=="pick_object" for t in decision["task_preview"])
    return ok

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode",choices=["mock","groq"],default="mock")
    p.add_argument("--model",default=os.environ.get("GROQ_MODEL",MODEL))
    p.add_argument("--case",choices=[c[0] for c in CASES],default="delivery")
    p.add_argument("--question",help="Câu hỏi bất kỳ, chỉ với --mode groq")
    p.add_argument("--benchmark",action="store_true",help="Chạy toàn bộ bộ case")
    p.add_argument("--quiet",action="store_true",help="Chỉ in kết quả; trace JSONL vẫn đầy đủ")
    p.add_argument("--max-rounds",type=int,default=10)
    a=p.parse_args()
    if a.question and (a.mode!="groq" or a.benchmark): p.error("--question chỉ dùng Groq và không dùng cùng --benchmark")
    if a.max_rounds<1 or a.max_rounds>20: p.error("--max-rounds phải trong 1–20")
    cases=CASES if a.benchmark else [next(c for c in CASES if c[0]==a.case)]
    stamp=datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    outdir=ROOT/"logs"/stamp
    outdir.mkdir(parents=True,exist_ok=False)
    rows=[]
    try:
        live=Groq(a.model) if a.mode=="groq" else None
    except RuntimeError as e:
        print(e,file=sys.stderr); return 2
    for case in cases:
        name,question,override,script,*_=case
        question=a.question or question
        print(f"\n[{a.mode}] {name}: {question}")
        trace=Trace(outdir/(name+".jsonl"),not a.quiet)
        try:
            d=run_agent(question,live or Mock(script),World(override),trace,a.max_rounds)
            outcome="UNSCORED" if a.question else ("PASS" if check_case(case,d) else "FAIL")
            row={"case":name,"question":question,"outcome":outcome,"decision":d,"usage":trace.usage}
        except (RuntimeError,KeyError,ValueError,TypeError) as e:
            row={"case":name,"question":question,"outcome":"ERROR","error":str(e),"usage":trace.usage}
        print(json.dumps(row,ensure_ascii=False,indent=2))
        rows.append(row)
        # Authentication/access/network failure should not spam provider.
        if row["outcome"]=="ERROR" and a.mode=="groq": break
    summary={"mode":a.mode,"model":a.model if live else Mock.model,"passed":sum(r["outcome"]=="PASS" for r in rows),"attempted":len(rows),"rows":rows}
    (outdir/"summary.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding="utf-8")
    print(f"\nSummary: {summary['passed']}/{summary['attempted']} PASS (UNSCORED excluded). Log: {outdir}")
    return int(any(r["outcome"] in ("FAIL","ERROR") for r in rows))

if __name__=="__main__": sys.exit(main())
