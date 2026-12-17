import contextlib
import io
import unittest
from agent import World, Trace, Mock, run_agent, CASES, check_case, final, search, FIXTURE

def request(world, intent, **p):
    return world.execute("submit_decision",{"kind":"MISSION","intent":intent,"goal":"test","resolved":p,"response_vi":"Giả lập."})

class TestWorld(unittest.TestCase):
    def test_scripted_benchmark(self):
        for c in CASES:
            with self.subTest(c[0]):
                decision=run_agent(c[1],Mock(c[3]),World(c[2]),Trace(verbose=False))
                self.assertTrue(check_case(c,decision))
    def test_invalid_tool(self):
        self.assertFalse(World().execute("cmd_vel", {"speed":1})["ok"])
    def test_type_validation(self):
        self.assertFalse(World().execute("search_location",{"query":103})["ok"])
    def test_mapping_blocks_motion(self):
        w=World({"mode":"MAPPING"}); w.execute("get_robot_state",{}); w.execute("search_location",{"query":"103"})
        self.assertIn("MOTION_BLOCKED",request(w,"NAVIGATE",destination_id="room_103")["errors"])
    def test_unknown_location_not_guessed(self):
        w=World(); w.execute("get_robot_state",{}); w.execute("search_location",{"query":"phòng 999"})
        self.assertIn("DESTINATION_NOT_GROUNDED",request(w,"NAVIGATE",destination_id="room_103")["errors"])
    def test_state_required(self):
        w=World(); w.execute("search_location",{"query":"103"})
        self.assertIn("STATE_NOT_READ",request(w,"NAVIGATE",destination_id="room_103")["errors"])
    def test_gripper_conflict(self):
        w=World({"gripper_state":"HOLDING","holding_object":"box_02"})
        w.execute("get_robot_state",{}); w.execute("search_location",{"query":"103"}); w.execute("search_object_memory",{"query":"hộp vật tư"})
        self.assertIn("GRIPPER_CONFLICT",request(w,"DELIVER_OBJECT",object_id="box_01",source_id="nurse_station",destination_id="room_103")["errors"])
    def test_low_battery(self):
        w=World({"battery_percent":5}); w.execute("get_robot_state",{}); w.execute("search_location",{"query":"103"})
        self.assertIn("LOW_BATTERY",request(w,"NAVIGATE",destination_id="room_103")["errors"])
    def test_reject_and_repair(self):
        w=World()
        script=[final("MISSION","NAVIGATE","Đi 103",{"destination_id":"room_103"}),
            ("get_robot_state",{}),("search_location",{"query":"103"}),
            final("MISSION","NAVIGATE","Đi 103",{"destination_id":"room_103"})]
        d=run_agent("Đi phòng 103",Mock(script),w,Trace(verbose=False))
        self.assertEqual(d["status"],"ACCEPTED_MOCK")
        self.assertIn("STATE_NOT_READ",w.failures)
    def test_ambiguous_object(self):
        self.assertEqual(len(search(FIXTURE["objects"],"hộp")),2)
    def test_unknown_room(self):
        self.assertEqual(search(FIXTURE["locations"],"999"),[])
    def test_does_not_publish_any_motion(self):
        w=World(); w.execute("get_robot_state",{}); w.execute("search_location",{"query":"103"})
        r=request(w,"NAVIGATE",destination_id="room_103")
        self.assertFalse(r["physical_execution"])

if __name__=="__main__": unittest.main(verbosity=2)
