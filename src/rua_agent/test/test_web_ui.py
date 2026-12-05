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
        self.assertIn("/assets/pkg/elrobot_description/meshes/base_link.stl", out)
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
