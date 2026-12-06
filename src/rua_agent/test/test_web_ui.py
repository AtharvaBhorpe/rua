"""Offline tests for the RUA 3D blueprint web UI bridge (`rua_agent.web_ui`)."""

import unittest
from pathlib import Path

from rua_agent import web_ui


SAMPLE_CELL_URDF = """
<robot name="cell">
  <link name="world"/>
  <link name="orange_base_link">
    <visual><geometry><mesh filename="package://elrobot_description/meshes/base_link.stl"/></geometry></visual>
  </link>
  <joint name="orange_joint_1" type="revolute">
    <parent link="world"/><child link="orange_base_link"/>
    <limit lower="-1.5" upper="1.5" effort="10" velocity="1"/>
  </joint>
  <joint name="orange_gripper" type="revolute">
    <parent link="orange_base_link"/><child link="orange_base_link"/>
    <limit lower="0" upper="2.2" effort="10" velocity="1"/>
  </joint>
  <joint name="black_joint_1" type="revolute">
    <parent link="world"/><child link="orange_base_link"/>
    <limit lower="-1.5" upper="1.5" effort="10" velocity="1"/>
  </joint>
  <joint name="so101_shoulder_pan" type="revolute">
    <parent link="world"/><child link="orange_base_link"/>
    <limit lower="-1.9" upper="1.9" effort="10" velocity="1"/>
  </joint>
</robot>
"""


class WebUiTest(unittest.TestCase):
    def test_rewrite_urdf_packages(self):
        out = web_ui.rewrite_urdf_packages(SAMPLE_CELL_URDF)
        self.assertIn('"pkg/elrobot_description/meshes/base_link.stl"', out)
        self.assertNotIn("package://", out)

    def test_extract_urdf_joints(self):
        joints = web_ui.extract_urdf_joints(SAMPLE_CELL_URDF)
        names = [j["name"] for j in joints]
        self.assertEqual(names, ["orange_joint_1", "orange_gripper", "black_joint_1", "so101_shoulder_pan"])
        self.assertEqual(joints[1]["id"], 8)

    def test_view_state_to_state_three_arms(self):
        jmeta = web_ui.extract_urdf_joints(SAMPLE_CELL_URDF)
        eye = [[1, 0, 0, 0.1], [0, 1, 0, 0.2], [0, 0, 1, 0.3], [0, 0, 0, 1]]
        v = {
            "q": {"orange_joint_1": 0.2, "orange_gripper": 0.5, "black_joint_1": -0.3, "so101_shoulder_pan": 0.4},
            "tcp": eye,
            "gripper": 0.8,
            "jaw_max": 0.052,
            "held": None,
            "arms": [
                {"name": "orange", "tcp": eye, "gripper": 0.8, "jaw_max": 0.052, "held": None},
                {"name": "black", "tcp": eye, "gripper": 0.5, "jaw_max": 0.052, "held": "cube_1"},
                {"name": "so101", "tcp": eye, "gripper": 0.9, "jaw_max": 0.04, "held": None},
            ],
            "cams": {"scene": {"size": [640, 480]}},
            "objects": [{"id": "cube_1", "source": "cam", "obb": {"center": [0.1, 0.0, 0.02], "size": [0.03, 0.03, 0.03]}}],
        }
        st = web_ui.view_state_to_state(v, jmeta)
        self.assertEqual(len(st["arms"]), 3)
        self.assertEqual([a["name"] for a in st["arms"]], ["orange", "black", "so101"])
        self.assertTrue(st["arms"][1]["gripper"]["holding"])
        markers = web_ui.view_state_to_markers(v, 1)
        self.assertEqual(len(markers["markers"]), 1)

    def test_ws_encode_text(self):
        frame = web_ui.ws_encode_text("hello")
        self.assertEqual(frame[0], 0x81)
        self.assertEqual(frame[1], 5)
        self.assertEqual(frame[2:], b"hello")


if __name__ == "__main__":
    unittest.main()


class TaskGateTest(unittest.TestCase):
    """/api/chat: no task without the operator's confirmation; one at a time; STOP kills the agent before the arms stop."""

    def setUp(self):
        import http.client, threading
        from http.server import ThreadingHTTPServer
        from pathlib import Path
        self.bridge = web_ui._BridgeState(Path("."))
        self.calls = []
        self.bridge.ep = type("Ep", (), {"stop": lambda s: self.calls.append("arm stop") or 0})()
        self.started = []
        self.bridge.tasks.start = lambda text, turn: self.started.append(text)
        self.bridge.tasks.kill = lambda: self.calls.append("agent kill") or True
        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), web_ui._make_handler(self.bridge))
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.conn = lambda: http.client.HTTPConnection("127.0.0.1", self.srv.server_address[1], timeout=5)

    def tearDown(self):
        self.srv.shutdown()
        self.srv.server_close()

    def post(self, path, obj):
        import json
        c = self.conn()
        c.request("POST", path, json.dumps(obj), {"Content-Type": "application/json"})
        r = c.getresponse()
        return r.status, json.loads(r.read())

    def test_lidar_sound_switch_reaches_the_harness(self):
        """The page's switch: the real monitor behind a fake harness; only a true / false changes it."""
        from rua_agent import lidar as L
        mon = L.LidarMonitor(L.MockLidarSource(), sounds=L.load_alarm_sounds())
        self.bridge.ep.call = lambda name, sound=None: (setattr(mon, "muted", not sound) if sound is not None else None, mon.status())[1]
        try:
            self.assertIs(self.post("/api/lidar", {})[1]["muted"], False)
            self.assertIs(self.post("/api/lidar", {"sound": False})[1]["muted"], True)
            self.assertIs(self.post("/api/lidar", {"sound": "yes"})[1]["muted"], True)   # not a bool: read only
            self.assertIs(self.post("/api/lidar", {"sound": True})[1]["muted"], False)
        finally:
            mon.close()

    def test_unconfirmed_task_is_refused(self):
        for body in ({"text": "pick the cube"}, {"text": "pick the cube", "confirmed": "yes"}, {"confirmed": True}):
            self.assertEqual(self.post("/api/chat", body)[0], 400)
        self.assertEqual(self.started, [])

    def test_confirmed_task_starts(self):
        self.assertEqual(self.post("/api/chat", {"text": "pick the cube", "confirmed": True})[0], 200)
        self.assertEqual(self.started, ["pick the cube"])

    def test_stop_kills_the_agent_first(self):
        self.assertEqual(self.post("/api/stop", {})[0], 200)
        self.assertEqual(self.calls, ["agent kill", "arm stop"])


class OneTaskTest(unittest.TestCase):
    def test_a_second_task_is_refused_while_one_runs(self):
        import threading
        from pathlib import Path
        b = web_ui._BridgeState(Path("."))
        hold = threading.Event()
        b.tasks._run = lambda text, turn: hold.wait(2)   # a task that is still starting (no process yet)
        b.tasks.running = False
        orig = b.tasks._run
        def run(text, turn):
            try:
                orig(text, turn)
            finally:
                b.tasks.running = False
        b.tasks._run = run
        b.tasks.start("one", "t1")
        with self.assertRaises(RuntimeError):
            b.tasks.start("two", "t2")
        hold.set()


class ManualToolTest(unittest.TestCase):
    """The page's Manual buttons, on the cell's own calls."""

    def setUp(self):
        self.calls = []

        def call(name, *a, **k):
            self.calls.append((name, a, k))
            return {"orange.plan_named": {"id": "p1"}, "orange.plan_joints": {"id": "p2"}, "orange.gripper": {"jaw_opening_m": 0.02, "stalled": True},
                    "orange.observe": {"q": {"orange_joint_1": 10.0}}}.get(name, {})
        self.ep = type("Ep", (), {"call": staticmethod(call)})()

    def test_home_plans_ready_and_runs_it(self):
        web_ui.manual_tool(self.ep, "home", {"arm": "orange"})
        self.assertEqual([c[0] for c in self.calls], ["orange.plan_named", "orange.execute"])
        self.assertEqual((self.calls[0][1], self.calls[1][1]), (("ready",), ("p1",)))

    def test_jog_adds_the_step_in_degrees(self):
        web_ui.manual_tool(self.ep, "move_joints", {"arm": "orange", "joints": {"orange_joint_1": 0.0872665, "1": 0.0872665}})
        goal = self.calls[1][1][0]
        self.assertAlmostEqual(goal["orange_joint_1"], 15.0, places=3)
        self.assertEqual(list(goal), ["orange_joint_1"])

    def test_gripper_and_unknown(self):
        self.assertIn("20 mm, stopped", web_ui.manual_tool(self.ep, "gripper", {"arm": "orange", "open": 0}))
        with self.assertRaises(ValueError):
            web_ui.manual_tool(self.ep, "gesture", {"arm": "orange"})
