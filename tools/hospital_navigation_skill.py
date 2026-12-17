#!/usr/bin/env python3
"""Nurse Robot V3 — navigation skill (ROS 2 Humble, simulation commissioning).

Offline commands: check, repair, list, search, pose, self-test.
ROS commands: plan (no movement), navigate (explicit simulation test).
No LLM and no direct /cmd_vel publishing.
"""
import argparse
import copy
import datetime
import json
import math
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import time
import unicodedata

DEFAULT_DB = "maps/semantic/hospital_places.json"
DEFAULT_MAP = "maps/rtabmap/hospital_final.yaml"
ID_RE = re.compile(r"^[a-z][a-z0-9_-]*$")


def normalize(value):
    value = unicodedata.normalize("NFD", value.casefold().replace("đ", "d"))
    value = "".join(c for c in value if unicodedata.category(c) != "Mn")
    return " ".join(re.findall(r"[a-z0-9]+", value))


class SemanticMemory:
    def __init__(self, path):
        self.path = Path(path)
        self.document = json.loads(self.path.read_text(encoding="utf-8"))
        if self.document.get("schema_version") != 1:
            raise ValueError("Không hỗ trợ schema_version khác 1.")
        self.metadata = self.document["map"]
        if self.metadata.get("frame_id") != "map":
            raise ValueError("Map phải dùng frame_id=map.")
        self.locations = {}
        self.names = {}
        self.errors = []
        for row in self.document["locations"]:
            key = row["id"]
            if not isinstance(key, str) or not ID_RE.fullmatch(key) or key in self.locations:
                raise ValueError(f"ID sai hoặc trùng: {key}")
            if not isinstance(row.get("name"), str) or not row["name"].strip():
                raise ValueError(f"Thiếu tên: {key}")
            if not isinstance(row.get("aliases"), list) or not all(isinstance(a,str) for a in row["aliases"]):
                raise ValueError(f"Alias không hợp lệ: {key}")
            if row.get("frame_id") != "map":
                raise ValueError(f"Frame khác map: {key}")
            p = row.get("pose")
            if not isinstance(p,dict) or not all(type(p.get(k)) in (int,float) and math.isfinite(p[k]) for k in ("x","y","yaw")):
                raise ValueError(f"Pose thiếu hoặc sai: {key}")
            if not -math.pi <= p["yaw"] <= math.pi:
                raise ValueError(f"Yaw ngoài [-pi, pi]: {key}")
            self.locations[key] = row
            for alias in [row["name"], *row["aliases"]]:
                norm = normalize(alias)
                if norm:
                    self.names.setdefault(norm, set()).add(key)
            if key == "reception" and row.get("type") != "reception":
                self.errors.append("reception: type phải là reception.")
            match = re.fullmatch(r"room_(\d+)", key)
            if match and normalize(row["name"]) != f"phong {match.group(1)}":
                self.errors.append(f"{key}: tên không khớp số phòng trong ID.")
        for alias, ids in self.names.items():
            if len(ids) > 1:
                self.errors.append(f"Tên/alias trùng '{alias}': {', '.join(sorted(ids))}")

    def list_locations(self):
        return copy.deepcopy(list(self.locations.values()))

    def search_location(self, query):
        # Exact ID or exact normalized name/alias only; no nearest-string guesses.
        if query.strip() in self.locations:
            return [copy.deepcopy(self.locations[query.strip()])]
        return [copy.deepcopy(self.locations[i]) for i in sorted(self.names.get(normalize(query), set()))]

    def resolve(self, query):
        matches = self.search_location(query)
        if not matches:
            raise ValueError(f"Không tìm thấy địa điểm: {query!r}")
        if len(matches) != 1:
            raise ValueError(f"Cần xác nhận địa điểm {query!r}: " +
                             ", ".join(row["id"] for row in matches))
        return matches[0]

    def get_location_pose(self, location_id):
        if location_id not in self.locations:
            raise ValueError(f"ID không tồn tại: {location_id}")
        return copy.deepcopy(self.locations[location_id]["pose"])

    def require_valid(self):
        if self.errors:
            raise ValueError("Cần sửa Semantic Map trước: " + "; ".join(self.errors))


def repair(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    rows = {r["id"]: r for r in data["locations"]}
    changes = []
    r = rows.get("room_111")
    if r and r.get("name") == "Phòng 110":
        r["name"] = "Phòng 111"
        r["aliases"] = ["111", "phòng số 111", "phòng một một một", "phong 111"]
        changes.append("room_111: name, aliases")
    r = rows.get("reception")
    if r and r.get("type") != "reception":
        r["type"] = "reception"
        changes.append("reception: type")
    if not changes:
        return {"changed": [], "message": "Không còn lỗi đã biết cần sửa."}
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    backup = path.with_name(path.name + ".bak_" + stamp)
    shutil.copy2(path, backup)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w",encoding="utf-8",dir=path.parent,delete=False) as f:
            temp = Path(f.name)
            json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp,path)
    finally:
        if temp and temp.exists():
            temp.unlink()
    return {"changed":changes,"backup":str(backup),"poses_changed":False}


def validate_map(memory, map_path):
    # Reuse exact coordinate and fingerprint implementation of the editor.
    from semantic_map_editor import OccupancyMap
    m = OccupancyMap(map_path)
    if m.metadata["sha256"] != memory.metadata.get("sha256"):
        raise ValueError("SHA256 bản đồ khác Semantic Map; không gửi goal.")
    for row in memory.list_locations():
        if m.pose_cell(row["pose"]) != "FREE":
            raise ValueError(f"{row['id']}: pose không nằm trên ô FREE.")
    return m


def expected_occupancy(m):
    # ROS OccupancyGrid is bottom-row-first, unknown=-1, free=0, occupied=100.
    table = bytes({"UNKNOWN":255,"FREE":0,"OCCUPIED":100}[m.classify(x)] for x in range(256))
    pix = m.image.tobytes().translate(table)
    return b"".join(pix[i*m.w:(i+1)*m.w] for i in range(m.h-1,-1,-1))


def yaw_quaternion(yaw):
    return math.sin(yaw/2), math.cos(yaw/2)


def output(value):
    print(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),flush=True)


class NavigationSkill:
    """ROS action adapter. Call from one executor thread; one owned goal at a time.

    navigate_to_location starts a goal; spin the node to update status.
    cancel_navigation cancels ONLY this instance's goal, not RViz goals.
    """
    def __init__(self, memory, m):
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.action import ActionClient
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from nav2_msgs.action import ComputePathToPose, NavigateToPose
        from nav_msgs.msg import OccupancyGrid
        from geometry_msgs.msg import PoseStamped
        from action_msgs.msg import GoalStatusArray, GoalStatus
        from tf2_ros import Buffer, TransformListener

        self.rclpy = rclpy
        self.memory, self.map = memory, m
        self.PoseStamped, self.ComputePath, self.Navigate = PoseStamped, ComputePathToPose, NavigateToPose
        self.GoalStatus = GoalStatus
        self.node = Node("hospital_navigation_skill", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self.node,spin_thread=False)
        self.planner = ActionClient(self.node,ComputePathToPose,"/compute_path_to_pose")
        self.navigator = ActionClient(self.node,NavigateToPose,"/navigate_to_pose")
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_msg = None
        self.nav_statuses = []
        self.map_sub = self.node.create_subscription(OccupancyGrid,"/map",self.on_map,qos)
        self.status_sub = self.node.create_subscription(GoalStatusArray,"/navigate_to_pose/_action/status",
                                                       self.on_status,qos)
        self.handle = None
        self.send_future = None
        self.result_future = None
        self.cancel_future = None
        self.cancel_requested = False
        self.target = None
        self.state = {"status":"IDLE"}
        self.last_feedback_print = 0.0

    def on_map(self,msg):
        self.map_msg = msg

    def on_status(self,msg):
        self.nav_statuses = [entry.status for entry in msg.status_list]

    def spin(self, seconds=0.1):
        self.rclpy.spin_once(self.node,timeout_sec=seconds)

    def prepare(self, timeout=20):
        from rclpy.time import Time
        from tf2_ros import TransformException
        end = time.monotonic()+timeout
        reason = "Chưa nhận /map."
        first_clock = None
        while time.monotonic() < end:
            self.spin()
            if self.map_msg is None:
                continue
            now = self.node.get_clock().now()
            if now.nanoseconds == 0:
                reason = "Chưa có /clock."
                continue
            if first_clock is None:
                first_clock = now.nanoseconds
                continue
            if now.nanoseconds <= first_clock:
                reason = "/clock chưa chạy hoặc Gazebo đang pause."
                continue
            try:
                tf = self.buffer.lookup_transform("map","base_footprint",Time())
                age = (now.nanoseconds-(tf.header.stamp.sec*10**9+tf.header.stamp.nanosec))/1e9
                if not -2.0 <= age <= 3.0:
                    reason = f"TF map -> base_footprint không đủ mới (age={age:.2f}s)."
                    continue
            except TransformException:
                reason = "Thiếu TF map -> base_footprint; kiểm tra AMCL và 2D Pose Estimate."
                continue
            self.check_runtime_map()
            self.ensure_idle()
            return
        raise RuntimeError(reason)

    def check_runtime_map(self):
        msg = self.map_msg
        m = self.map
        info = msg.info
        q = info.origin.orientation
        # Quaternion q and -q represent the same orientation.
        z,w = yaw_quaternion(m.origin[2])
        close = lambda a,b: math.isclose(a,b,rel_tol=0,abs_tol=1e-5)
        if (msg.header.frame_id != "map" or info.width != m.w or info.height != m.h
            or not close(info.resolution,m.res)
            or not close(info.origin.position.x,m.origin[0])
            or not close(info.origin.position.y,m.origin[1])
            or not close(info.origin.position.z,0)
            or not close(q.x,0) or not close(q.y,0)
            or not ((close(q.z,z) and close(q.w,w)) or (close(q.z,-z) and close(q.w,-w)))):
            raise RuntimeError("Hình học /map đang chạy không khớp bản đồ semantic.")
        # Exact occupancy check avoids accepting a different map with the same dimensions.
        actual = bytes((int(v)&255 for v in msg.data))
        expected = expected_occupancy(m)
        if actual != expected:
            count = sum(a!=b for a,b in zip(actual,expected))
            raise RuntimeError(f"Dữ liệu /map không khớp PGM/YAML ({count} ô khác hoặc sai kích thước).")

    def ensure_idle(self):
        s = self.GoalStatus
        if any(v in (s.STATUS_ACCEPTED,s.STATUS_EXECUTING,s.STATUS_CANCELING) for v in self.nav_statuses):
            raise RuntimeError("Nav2 đang có mission khác. Hãy hủy/hoàn tất trước khi thử skill.")

    def pose_message(self, row):
        p = self.PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.node.get_clock().now().to_msg()
        pose = row["pose"]
        p.pose.position.x = float(pose["x"])
        p.pose.position.y = float(pose["y"])
        p.pose.orientation.z,p.pose.orientation.w = yaw_quaternion(pose["yaw"])
        return p

    def send(self,client,goal,kind,row):
        if self.state["status"] in ("SENDING","ACTIVE","CANCEL_REQUESTED"):
            raise RuntimeError("Skill đang có goal chưa kết thúc.")
        if not client.wait_for_server(timeout_sec=5):
            raise RuntimeError(f"Action server {kind} chưa sẵn sàng.")
        self.target = row
        self.handle = self.result_future = self.cancel_future = None
        self.cancel_requested = False
        self.state = {"status":"SENDING","action":kind,"location_id":row["id"]}
        self.send_future = client.send_goal_async(goal,feedback_callback=self.feedback if kind=="navigate" else None)
        self.send_future.add_done_callback(self.accepted)

    def accepted(self,future):
        try:
            self.handle = future.result()
            if not self.handle.accepted:
                self.state["status"] = "REJECTED"
                return
            self.state["status"] = "ACTIVE"
            self.result_future = self.handle.get_result_async()
            self.result_future.add_done_callback(self.finished)
            if self.cancel_requested:
                self.cancel_navigation()
        except Exception as exc:
            self.state.update(status="UNKNOWN",error=str(exc))

    def feedback(self,event):
        f=event.feedback
        def seconds(d):
            return d.sec+d.nanosec/1e9
        self.state.update(distance_remaining_m=(round(f.distance_remaining,3) if math.isfinite(f.distance_remaining) else None),
                          navigation_time_s=round(seconds(f.navigation_time),2),
                          estimated_time_remaining_s=round(seconds(f.estimated_time_remaining),2),
                          recoveries=int(f.number_of_recoveries))
        if time.monotonic()-self.last_feedback_print>=1:
            self.last_feedback_print=time.monotonic()
            output(self.get_navigation_status())

    def finished(self,future):
        try:
            response=future.result()
            s=self.GoalStatus
            state={s.STATUS_SUCCEEDED:"SUCCEEDED",s.STATUS_CANCELED:"CANCELED",
                   s.STATUS_ABORTED:"ABORTED"}.get(response.status,"UNKNOWN")
            self.state["status"]=state
            self.state["ros_action_status"]=int(response.status)
            result=response.result
            if hasattr(result,"error_code"):
                self.state["error_code"]=int(result.error_code)
            if self.state["action"]=="plan" and state=="SUCCEEDED":
                poses=result.path.poses
                if not poses:
                    self.state.update(status="ABORTED",error="Planner trả path rỗng.")
                    return
                pts=[(p.pose.position.x,p.pose.position.y) for p in poses]
                self.state["path_poses"]=len(pts)
                self.state["path_length_m"]=round(sum(math.hypot(b[0]-a[0],b[1]-a[1])
                                                    for a,b in zip(pts,pts[1:])),3)
                target=self.target["pose"]
                self.state["endpoint_error_m"]=round(math.hypot(pts[-1][0]-target["x"],
                                                                  pts[-1][1]-target["y"]),3)
        except Exception as exc:
            self.state.update(status="UNKNOWN",error=str(exc))

    def get_navigation_status(self):
        return copy.deepcopy(self.state)

    def cancel_navigation(self):
        if self.state["status"] not in ("SENDING","ACTIVE","CANCEL_REQUESTED"):
            return False
        self.cancel_requested=True
        self.state["status"]="CANCEL_REQUESTED"
        if self.handle is not None and self.handle.accepted and self.cancel_future is None:
            self.cancel_future=self.handle.cancel_goal_async()
            def canceled(future):
                try:
                    self.state["cancel_accepted"]=bool(future.result().goals_canceling)
                except Exception as exc:
                    self.state["cancel_error"]=str(exc)
            self.cancel_future.add_done_callback(canceled)
        return True

    def plan_to_location(self,location_id,planner_id=""):
        row=self.memory.resolve(location_id)
        self.memory.require_valid()
        self.prepare()
        goal=self.ComputePath.Goal()
        goal.goal=self.pose_message(row)
        goal.use_start=False
        goal.planner_id=planner_id
        self.send(self.planner,goal,"plan",row)

    def navigate_to_location(self,location_id,*,execute=False,allow_unverified=False):
        row=self.memory.resolve(location_id)
        self.memory.require_valid()
        if not execute:
            raise RuntimeError("Cần xác nhận --execute cho thử nghiệm mô phỏng.")
        if row.get("pose_verified") is not True and not allow_unverified:
            raise RuntimeError("Pose chưa xác minh. Chỉ dùng --allow-unverified trong Gazebo có giám sát.")
        self.prepare()
        goal=self.Navigate.Goal()
        goal.pose=self.pose_message(row)
        goal.behavior_tree=""
        self.send(self.navigator,goal,"navigate",row)

    def wait(self,timeout):
        active=("SENDING","ACTIVE","CANCEL_REQUESTED")
        end=time.monotonic()+timeout
        try:
            while self.state["status"] in active and time.monotonic()<end:
                self.spin()
        except KeyboardInterrupt:
            self.state["reason"]="operator_interrupt"
        else:
            if self.state["status"] in active:
                self.state["reason"]="timeout"
        if self.state["status"] in active:
            self.cancel_navigation()
            print("Đang chờ Nav2 xác nhận hủy goal...",file=sys.stderr)
            end=time.monotonic()+15
            try:
                while self.state["status"] in active and time.monotonic()<end:
                    self.spin()
            except KeyboardInterrupt:
                pass
            if self.state["status"] in active:
                self.state["status"]="UNKNOWN"
                self.state["warning"]="Chưa xác nhận hủy; kiểm tra/hủy goal trong RViz, không coi robot đã dừng."
        return self.get_navigation_status()


def self_test():
    with tempfile.TemporaryDirectory() as folder:
        p=Path(folder)/"places.json"
        base={"frame_id":"map","floor":"1","type":"room","pose":{"x":1.2,"y":-3.4,"yaw":1.57},"pose_verified":False}
        rows=[dict(base,id="room_110",name="Phòng 110",aliases=["110"]),
              dict(base,id="room_111",name="Phòng 110",aliases=["110"],pose={"x":7,"y":8,"yaw":-1.5}),
              dict(base,id="reception",name="Khu lễ tân",aliases=["quầy lễ tân"],type="quầy lễ tân")]
        p.write_text(json.dumps({"schema_version":1,"map":{"frame_id":"map"},"locations":rows}))
        m=SemanticMemory(p)
        assert len(m.search_location("phong 110"))==2 and m.errors
        try:
            m.resolve("110")
            raise AssertionError("Ambiguous match accepted")
        except ValueError:
            pass
        before={r["id"]:r["pose"] for r in rows}
        result=repair(p)
        assert Path(result["backup"]).exists() and len(result["changed"])==2
        m=SemanticMemory(p)
        assert not m.errors
        assert m.resolve("PHÒNG 111")["id"]=="room_111"
        assert m.resolve("phong so 111")["id"]=="room_111"
        assert m.resolve("quay le tan")["id"]=="reception"
        assert m.search_location("phong 999")==[]
        assert all(m.get_location_pose(k)==v for k,v in before.items())
        assert not repair(p)["changed"]
        z,w=yaw_quaternion(math.pi)
        assert abs(z-1)<1e-8 and abs(w)<1e-8
        from semantic_map_editor import OccupancyMap
        from PIL import Image
        import yaml
        folder=Path(folder)
        image=Image.new("L",(2,2))
        image.putdata([0,255,205,255])
        image.save(folder/"test.pgm")
        config={"image":"test.pgm","resolution":0.05,"origin":[0,0,0],
                "negate":0,"occupied_thresh":0.5,"free_thresh":0.196}
        (folder/"test.yaml").write_text(yaml.safe_dump(config))
        map_=OccupancyMap(folder/"test.yaml")
        assert expected_occupancy(map_)==bytes([255,0,100,0])
        doc=m.document
        doc["map"]=map_.metadata
        for loc in doc["locations"]:
            loc["pose"]={"x":0.075,"y":0.025,"yaw":0.0}
        p.write_text(json.dumps(doc))
        assert validate_map(SemanticMemory(p),folder/"test.yaml").w==2
        config["origin"][0]=1
        (folder/"test.yaml").write_text(yaml.safe_dump(config))
        try:
            validate_map(SemanticMemory(p),folder/"test.yaml")
        except ValueError:
            pass
        else:
            raise AssertionError("Changed map accepted")
    # Exercise goal accepted / canceled / terminal result handling without ROS.
    from types import SimpleNamespace
    class Future:
        def __init__(self,value=None):
            self.value=value
            self.callbacks=[]
        def result(self):
            return self.value
        def add_done_callback(self,fn):
            self.callbacks.append(fn)
        def complete(self,value):
            self.value=value
            for fn in self.callbacks:
                fn(self)
    skill=NavigationSkill.__new__(NavigationSkill)
    skill.GoalStatus=SimpleNamespace(STATUS_SUCCEEDED=4,STATUS_CANCELED=5,STATUS_ABORTED=6)
    skill.state={"status":"SENDING","action":"navigate","location_id":"room_111"}
    skill.handle=skill.result_future=skill.cancel_future=None
    skill.cancel_requested=False
    terminal=Future()
    cancel=Future()
    handle=SimpleNamespace(accepted=True,get_result_async=lambda:terminal,cancel_goal_async=lambda:cancel)
    assert skill.cancel_navigation() and skill.state["status"]=="CANCEL_REQUESTED"
    skill.accepted(Future(handle))
    assert skill.cancel_future is cancel and skill.state["status"]=="CANCEL_REQUESTED"
    cancel.complete(SimpleNamespace(goals_canceling=[1]))
    assert skill.state["cancel_accepted"] is True
    terminal.complete(SimpleNamespace(status=5,result=SimpleNamespace()))
    assert skill.get_navigation_status()["status"]=="CANCELED"
    skill.state={"status":"ACTIVE","action":"navigate"}
    skill.finished(Future(SimpleNamespace(status=4,result=SimpleNamespace())))
    assert skill.state["status"]=="SUCCEEDED"
    skill.state={"status":"SENDING","action":"navigate"}
    skill.accepted(Future(SimpleNamespace(accepted=False)))
    assert skill.state["status"]=="REJECTED"
    print("PASS: exact grounding, ambiguity, accent normalization, repair+backup, unchanged pose, "
          "yaw quaternion, occupancy row order, map validation, and mock action lifecycle.")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--db",default=DEFAULT_DB)
    p.add_argument("--map",default=DEFAULT_MAP)
    sub=p.add_subparsers(dest="command",required=True)
    for name in ("check","repair","list","self-test"):
        sub.add_parser(name)
    for name in ("search","pose","plan","navigate"):
        q=sub.add_parser(name)
        q.add_argument("query",help="ID, tên hoặc alias chính xác")
        if name in ("plan","navigate"):
            q.add_argument("--timeout",type=float,default=300 if name=="navigate" else 30)
            q.add_argument("--planner-id",default="")
        if name=="navigate":
            q.add_argument("--execute",action="store_true")
            q.add_argument("--allow-unverified",action="store_true")
    a=p.parse_args()
    try:
        if a.command=="self-test":
            self_test()
            return 0
        if a.command=="repair":
            output(repair(Path(a.db)))
            return 0
        memory=SemanticMemory(a.db)
        if a.command=="check":
            m=validate_map(memory,a.map)
            report={"locations":len(memory.locations),"verified":sum(r.get("pose_verified") is True for r in memory.locations.values()),
                    "map_sha256":m.metadata["sha256"],"map_cells":"FREE","errors":memory.errors,
                    "ok":not memory.errors}
            output(report)
            return 0 if report["ok"] else 2
        if a.command=="list":
            output(memory.list_locations())
            return 0
        if a.command=="search":
            matches=memory.search_location(a.query)
            output({"query":a.query,"matches":matches,"status":"FOUND" if len(matches)==1 else "AMBIGUOUS" if matches else "NOT_FOUND"})
            return 0 if len(matches)==1 else 2
        row=memory.resolve(a.query)
        if a.command=="pose":
            output({"id":row["id"],"pose":row["pose"],"frame_id":"map","pose_verified":row.get("pose_verified",False)})
            return 0
        memory.require_valid()
        m=validate_map(memory,a.map)
        if not math.isfinite(a.timeout) or a.timeout<=0:
            raise ValueError("timeout phải hữu hạn và > 0.")
        if a.command=="navigate" and (not a.execute or (row.get("pose_verified") is not True and not a.allow_unverified)):
            raise ValueError("Chỉ chạy thử Gazebo với --execute và (nếu pose chưa xác minh) --allow-unverified.")
        if os.environ.get("ROS_DOMAIN_ID")!="34" or os.environ.get("ROS_LOCALHOST_ONLY")!="1":
            raise ValueError("Bản thử nghiệm chỉ cho ROS_DOMAIN_ID=34 và ROS_LOCALHOST_ONLY=1.")
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        # Keep ROS context alive during Ctrl+C so the owned goal can be canceled.
        rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
        skill=None
        try:
            skill=NavigationSkill(memory,m)
            print("Target:",row["id"],row["pose"],file=sys.stderr)
            skill.plan_to_location(row["id"],a.planner_id)
            result=skill.wait(min(a.timeout,30))
            output(result)
            if result["status"]!="SUCCEEDED":
                return 3
            if a.command=="plan":
                return 0
            skill.navigate_to_location(row["id"],execute=a.execute,allow_unverified=a.allow_unverified)
            result=skill.wait(a.timeout)
            output(result)
            return 0 if result["status"]=="SUCCEEDED" else 3
        except KeyboardInterrupt:
            if skill:
                skill.cancel_navigation()
                output(skill.wait(0))
            return 130
        finally:
            if skill:
                skill.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    except (ValueError,KeyError,OSError,ImportError,RuntimeError,TypeError) as exc:
        output({"status":"ERROR","error":str(exc)})
        return 2


if __name__=="__main__":
    sys.exit(main())
