"""Offline integration tests: fake ROS and fake Agent, actual JSONL subprocess.
No microphone, Ollama, hardware or actual movement.
"""
from pathlib import Path
import json
import os
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest

from voice_nav_bridge import VoiceNavClient,is_stop,confirmation_target

SKILL = '''
import time
class SemanticMemory:
    def __init__(self,p):
        self.rows=[{"id":"room_103","name":"Phòng 103","aliases":["103","phòng một không ba"],
                    "pose":{"x":1,"y":2,"yaw":0},"pose_verified":False},
                   {"id":"reception","name":"Khu lễ tân","aliases":["lễ tân"],
                    "pose":{"x":2,"y":3,"yaw":0},"pose_verified":False},
                   {"id":"stairs_01","name":"Cầu thang 1","aliases":["cầu thang một","cầu thang số 1"],
                    "pose":{"x":3,"y":4,"yaw":0},"pose_verified":False},
                   {"id":"stairs_02","name":"Cầu thang 2","aliases":["cầu thang hai","cầu thang số 2"],
                    "pose":{"x":5,"y":6,"yaw":0},"pose_verified":False}]
        self.locations={r["id"]:r for r in self.rows}
    def require_valid(self): pass
    def list_locations(self): return self.rows
    def search_location(self,q):
        from voice_nav_bridge import norm
        return [r for r in self.rows if norm(q) in [norm(v) for v in [r["id"],r["name"],*r["aliases"]]]]
    def resolve(self,q): return self.search_location(q)[0]
def validate_map(*a): return None
class NavigationSkill:
    def __init__(self,*a):
        self.state={"status":"IDLE"}
        self.node=type("Node",(),{"destroy_node":lambda self:None})()
    def spin(self,s):
        time.sleep(min(s,.02))
        if self.state["status"]=="ACTIVE" and time.monotonic()>=self.end:
            self.state={"status":"SUCCEEDED"}
    def get_navigation_status(self): return dict(self.state)
    def plan_to_location(self,ident): self.state={"status":"SUCCEEDED","action":"plan"}
    def wait(self,t): return self.get_navigation_status()
    def navigate_to_location(self,ident,*,execute,allow_unverified):
        assert execute and allow_unverified
        self.state={"status":"ACTIVE","location_id":ident,"distance_remaining_m":1}
        self.end=time.monotonic()+1.0
    def cancel_navigation(self): self.state={"status":"CANCELED"}
'''
AGENT = '''
def read_robot_state(skill): return {"ready_for_planning":True}
def exact_location_matches(memory,q):
    from voice_nav_bridge import norm
    if norm(q) in ("phong mot tram linh ba","phong mot tram le ba"):
        q="phòng 103"
    return memory.search_location(q)
def navigation_tail(text):
    from voice_nav_bridge import norm
    s=norm(text)
    if s.startswith("di toi ") or s.startswith("di den "):
        return s[7:]
    return None
class Agent:
    def __init__(self,*a): pass
    def analyze(self,q):
        from voice_nav_bridge import norm
        q=norm(q)
        if q=="chao":
            return {"decision":{"kind":"ANSWER","intent":"CONVERSATION","response_vi":"Xin chào"}}
        if q=="di den cau thang":
            return {"decision":{"kind":"CLARIFY","intent":"UNCLEAR",
                "response_vi":"Dạ, anh muốn đến Cầu thang 1 hay Cầu thang 2?",
                "choices":[{"id":"stairs_01","name":"Cầu thang 1"},{"id":"stairs_02","name":"Cầu thang 2"}]}}
        if q=="di den cau thang 1":
            return {"decision":{"kind":"MISSION","intent":"NAVIGATE","resolved":{"destination_id":"stairs_01"}}}
        if q=="di den cau thang 2":
            return {"decision":{"kind":"MISSION","intent":"NAVIGATE","resolved":{"destination_id":"stairs_02"}}}
        if q=="cau thang mot":
            return {"decision":{"kind":"CLARIFY","intent":"NAVIGATE","response_vi":"Anh muốn đi đâu?","choices":[]}}
        return {"decision":{"kind":"MISSION","intent":"NAVIGATE","resolved":{"destination_id":"room_103"}}}
'''
BASE = '''
class Trace:
    def __init__(self,*a,**k): pass
    def record(self,*a): pass
class base:
    Trace=Trace
class Ollama:
    def __init__(self,*a): pass
'''
class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        ws=Path(self.temp.name)
        tools=ws/"tools"
        tools.mkdir()
        (tools/"hospital_navigation_skill.py").write_text(SKILL)
        (tools/"qwen_navigation_agent.py").write_text(AGENT)
        (tools/"qwen_agent_v32.py").write_text(BASE)
        (tools/"rclpy").mkdir()
        (tools/"rclpy"/"__init__.py").write_text("def init(**a): pass\ndef ok(): return True\ndef shutdown(): pass\n")
        (tools/"rclpy"/"signals.py").write_text("class SignalHandlerOptions: NO=0\n")
        self.old={k:os.environ.get(k) for k in ("ROS_DOMAIN_ID","ROS_LOCALHOST_ONLY")}
        os.environ.update(ROS_DOMAIN_ID="34",ROS_LOCALHOST_ONLY="1")
        self.args=SimpleNamespace(nav_python=sys.executable,nav_workspace=str(ws),nav_agent_dir=str(ws),
                                 model="fake",nav_timeout=10,nav_execute=True,nav_allow_unverified=True)
        self.bridge=None
    def tearDown(self):
        if self.bridge:
            self.bridge.close()
        for k,v in self.old.items():
            if v is None: os.environ.pop(k,None)
            else: os.environ[k]=v
        self.temp.cleanup()
    def start(self,execute=True):
        self.args.nav_execute=execute
        self.bridge=VoiceNavClient(self.args)
        return self.bridge
    def test_preview_no_motion(self):
        b=self.start(False)
        self.assertNotIn("pending",b.handle("Đi tới phòng 103"))
        self.assertFalse(b.handle("xác nhận phòng 103").get("active",False))
    def test_confirm_requires_target_then_cancel(self):
        b=self.start()
        self.assertNotIn("active",b.handle("xác nhận phòng 103"))
        self.assertIn("pending",b.handle("Đi tới phòng 103"))
        self.assertFalse(b.handle("xác nhận lễ tân")["ok"])
        self.assertIn("pending",b.handle("Đi tới phòng 103"))
        self.assertTrue(b.handle("xác nhận phòng một không ba")["active"])
        self.assertFalse(b.handle("đi phòng 101").get("active",False))
        self.assertTrue(b.handle("robot ơi dừng lại")["ok"])
        self.assertTrue(b.event_flag.wait(3))
        self.assertIn("hủy",b.drain_events()[0])
        self.assertFalse(b.active)
    def test_success_event_and_status(self):
        b=self.start()
        b.handle("Đi tới phòng 103")
        b.handle("xác nhận 103")
        self.assertTrue(b.handle("còn bao xa")["active"])
        self.assertTrue(b.event_flag.wait(4))
        self.assertIn("đã đến",b.drain_events()[0])
        self.assertFalse(b.active)
    def test_short_confirmation_and_asr_retries(self):
        b=self.start()
        self.assertNotIn("active",b.handle("đồng ý"))
        proposal=b.handle("em bắt đầu nhiệm vụ đi đến phòng một không ba đi")
        token=proposal["pending"]["token"]
        retry=b.handle("không một không ba")
        self.assertEqual(retry["pending"]["token"],token)
        self.assertFalse(retry.get("active",False))
        retry=b.handle("phòng một trăm linh ba")
        self.assertEqual(retry["pending"]["token"],token)
        self.assertFalse(retry.get("active",False))
        self.assertTrue(b.handle("đồng ý")["active"])
        b.handle("dừng lại")
        self.assertTrue(b.event_flag.wait(3))
        self.assertIn("hủy",b.drain_events()[0])
    def test_changed_target_and_no(self):
        b=self.start()
        b.handle("đi đến phòng 103")
        res=b.handle("phòng 120")
        self.assertNotIn("pending",res)
        self.assertNotIn("active",b.handle("đồng ý"))
        b.handle("đi đến phòng 103")
        self.assertNotIn("pending",b.handle("không"))
        self.assertNotIn("active",b.handle("đồng ý"))
    def test_same_target_confirmation_spoken_number(self):
        b=self.start()
        b.handle("đi đến phòng 103")
        self.assertTrue(b.handle("xác nhận phòng một trăm linh ba")["active"])
        b.handle("dừng lại")
        self.assertTrue(b.event_flag.wait(3))
        b.drain_events()
    def test_discard(self):
        b=self.start()
        b.handle("Đi tới phòng 103")
        b.discard()
        self.assertNotIn("active",b.handle("xác nhận phòng 103"))
    def test_clarify_alias_and_confirm(self):
        b=self.start()
        res=b.handle("đi đến cầu thang")
        self.assertIn("clarification",res)
        self.assertEqual(len(res["clarification"]["choices"]),2)
        self.assertFalse(res.get("active",False))
        res=b.handle("cầu thang một")
        self.assertEqual(res["pending"]["id"],"stairs_01")
        self.assertFalse(res.get("active",False))
        self.assertTrue(b.handle("đồng ý")["active"])
        self.assertTrue(b.event_flag.wait(4))
        self.assertIn("Cầu thang 1",b.drain_events()[0])
    def test_clarify_ordinal_and_no_motion_without_confirmation(self):
        b=self.start()
        b.handle("đi đến cầu thang")
        res=b.handle("số hai")
        self.assertEqual(res["pending"]["id"],"stairs_02")
        self.assertFalse(b.active)
        b.discard()
        self.assertNotIn("active",b.handle("đồng ý"))
    def test_clarify_unintelligible_and_yes(self):
        b=self.start()
        proposal=b.handle("đi đến cầu thang")["clarification"]
        for text in ("đồng ý","không một không ba","cả hai","phòng 103"):
            res=b.handle(text)
            self.assertEqual(res["clarification"]["token"],proposal["token"])
            self.assertNotIn("active",res)
        res=b.handle("cái thứ hai")
        self.assertEqual(res["pending"]["id"],"stairs_02")
    def test_clarification_cancel_and_discard(self):
        b=self.start()
        b.handle("đi đến cầu thang")
        self.assertNotIn("clarification",b.handle("không"))
        self.assertNotIn("active",b.handle("đồng ý"))
        b.handle("đi đến cầu thang")
        b.discard()
        self.assertNotIn("pending",b.handle("cầu thang một"))
    def test_clarify_replaced_by_complete_request(self):
        b=self.start()
        b.handle("đi đến cầu thang")
        res=b.handle("đi tới phòng 103")
        self.assertEqual(res["pending"]["id"],"room_103")
        self.assertFalse(b.active)
    def test_stop_words(self):
        self.assertTrue(is_stop("Robot ơi, dừng lại!"))
        self.assertFalse(is_stop("Đừng dừng lại"))
        self.assertFalse(is_stop("Đi tới phòng 103"))

if __name__=="__main__":
    unittest.main()
