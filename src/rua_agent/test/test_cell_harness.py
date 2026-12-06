"""One harness per arm inside the cell: positions in the cell frame, each arm's own box and heading from its base, its own
calibration moved into the cell frame, one scene model for all with a held object per arm. No ROS."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from rua_agent import geometry as G
from rua_agent.calibration import CalibMixin
from rua_agent.harness import Harness
from rua_agent.plan import Plan
from rua_agent.rpc import HarnessError
from rua_agent.scene import SceneMixin
from rua_agent.scene_model import ArmScene, Obj, SceneModel

WS = {"x": [0.0, 0.3], "y": [-0.2, 0.2], "z": [0.0, 0.3]}


def base(yaw_deg, xyz):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = xyz
    return T


def arm(T_wb=None, **more):
    T_wb = np.eye(4) if T_wb is None else T_wb
    return SimpleNamespace(T_wb=T_wb, T_bw=np.linalg.inv(T_wb), in_cell=more.pop("in_cell", True), name="orange",
                           cfg={"workspace": {k: list(v) for k, v in WS.items()}, "table_z": 0.0}, **more)


# ---------------------------------------------------------------- the workspace box is the arm's own
def test_workspace_checked_in_the_base_frame():
    h = arm(base(180, (0.4, 0, 0)))                      # 0.4 m along the cell's x, facing back towards the origin
    Harness._check_target(h, np.array([0.3, 0.0, 0.1]))  # 0.1 m in front of this base: inside its box
    with pytest.raises(HarnessError, match="workspace"):
        Harness._check_target(h, np.array([0.5, 0.0, 0.1]))   # behind it
    Harness._check_target(arm(), np.array([0.1, 0.0, 0.1]))   # one arm alone: the cell frame is its own
    with pytest.raises(HarnessError, match="workspace"):
        Harness._check_target(arm(), np.array([0.5, 0.0, 0.1]))


def test_a_plans_tool_path_is_checked_in_the_base_frame():
    T_wb = base(180, (0.4, 0, 0))
    poses = [base(0, (0.35, 0, 0.1)), base(0, (0.33, 0, 0.1))]   # cell x 0.35: outside a box at the origin, 5 cm in front of this base
    args = ("p1", "test", ["j"], [[0.0], [0.1]], [0.0, 1.0], poses, WS, 1.0, 0)
    assert not Plan(*args, to_box=np.linalg.inv(T_wb)).issues
    assert [i["kind"] for i in Plan(*args).issues] == ["workspace"]


# ---------------------------------------------------------------- the tool's heading is from the arm's base
def test_tool_heading_from_the_base():
    h = arm(base(90, (0.0, -0.4, 0.0)))                  # facing the cell's +y
    R = G.matrix_from_quat(Harness._tool_quat(h, np.array([0.0, -0.2, 0.05]), 45.0, None))
    assert R[:2, 2] / np.linalg.norm(R[:2, 2]) == pytest.approx([0.0, 1.0], abs=1e-6)   # approach leans away from this base
    assert R[2, 2] == pytest.approx(-math.sin(math.radians(45)))
    R = G.matrix_from_quat(Harness._tool_quat(arm(), np.array([0.2, 0.0, 0.05]), 45.0, None))
    assert R[:2, 2] / np.linalg.norm(R[:2, 2]) == pytest.approx([1.0, 0.0], abs=1e-6)   # one arm alone: as before


def test_jaw_yaw_is_given_in_the_cell_frame():
    for T_wb in (base(90, (0.0, -0.4, 0.0)), base(-90, (0.0, 0.4, 0.0)), np.eye(4)):
        R = G.matrix_from_quat(Harness._tool_quat(arm(T_wb), np.array([0.05, 0.0, 0.05]), 90.0, 30.0))
        assert R[:, 2] == pytest.approx([0, 0, -1], abs=1e-6)                             # straight down
        assert abs(R[:2, 0] @ [math.cos(math.radians(30)), math.sin(math.radians(30))]) == pytest.approx(1.0, abs=1e-6)   # jaws close along 30 deg in the cell


# ---------------------------------------------------------------- an arm's calibration, in the cell frame
def calib_arm(T_wb, in_cell):
    T_base_cam, T_base_board = base(10, (0.2, 0.1, 0.7)), base(-90, (0.3, 0.2, 0.0088))
    got = {"scene_camera": {"T_base_cam": T_base_cam.tolist()}, "wrist_camera": {"T_tcp_cam": base(5, (0, 0, 0.05)).tolist()},
           "robot": {"joint_offsets_rad": [0.0, 0.05], "T_tcp_marker": np.eye(4).tolist()},
           "table": {"T_base_board": T_base_board.tolist(), "table_z": 0.0088}}
    h = arm(T_wb, in_cell=in_cell, workdir=Path("/nowhere"), cfg_name="a", arm=SimpleNamespace(offsets=None),
            cams={"scene": SimpleNamespace(T=None), "wrist": SimpleNamespace(T=None)},
            world=SimpleNamespace(calibration_store=lambda d: SimpleNamespace(load=lambda: got)))
    h._table_at = lambda z: CalibMixin._table_at(h, z)
    CalibMixin._init_calib(h)
    return h, T_base_cam, T_base_board


def test_calibration_loads_into_the_cell_frame():
    T_wb = base(90, (0.15, -0.37, -0.012))
    h, T_base_cam, T_base_board = calib_arm(T_wb, in_cell=True)
    assert h.cams["scene"].T == pytest.approx(T_wb @ T_base_cam)          # a fixed camera: where it stands in the cell
    assert h.cams["wrist"].T == pytest.approx(base(5, (0, 0, 0.05)))      # on the tool: no frame to change
    assert h.T_base_board == pytest.approx(T_wb @ T_base_board)
    assert h.arm.offsets == pytest.approx([0.0, 0.05])
    assert h.cfg["table_z"] == 0.0                                        # the cell frame lies on the table
    assert h.cfg["workspace"]["z"] == pytest.approx([0.0088, 0.3088])     # its box is in its own frame: floor on its own table height


def test_one_arm_alone_loads_its_calibration_as_before():
    h, T_base_cam, T_base_board = calib_arm(np.eye(4), in_cell=False)
    assert h.cams["scene"].T == pytest.approx(T_base_cam) and h.T_base_board == pytest.approx(T_base_board)
    assert h.cfg["table_z"] == 0.0088 and h.cfg["workspace"]["z"] == pytest.approx([0.0088, 0.3088])


@pytest.mark.parametrize("call", ["calibrate_scene", "calibrate_wrist", "calibrate_depth"])   # not relocalize_camera: it runs in the cell (no motion)
def test_calibration_is_refused_inside_the_cell(call):
    if not hasattr(CalibMixin, call):
        pytest.skip(f"no {call}")
    with pytest.raises(HarnessError, match="own stack"):
        h = arm(base(90, (0, -0.4, 0)), cfg_name="elrobot")
        h._own_stack = lambda what: CalibMixin._own_stack(h, what)
        getattr(CalibMixin, call)(h)


# ---------------------------------------------------------------- one scene model, a held object per arm
def box(oid, xy):
    return Obj(oid, "box", (200, 0, 0), np.array([*xy, 0.015]), np.array([0.03, 0.03, 0.03]), 0.0, 0.0, source="perception")


def test_shared_harnesses_share_one_scene():
    m = SceneModel()
    orange, black = ArmScene(m, "orange"), ArmScene(m, "black")
    orange.update([box(None, (0.1, 0.0))])
    (o,) = black.all()                                                    # seen through one arm, known to the other
    gone, changed = orange.changes()
    assert [c.id for c in changed] == [o.id]
    assert black.changes() == ([], [])                                    # MoveIt is told once, not once per arm


def test_each_arm_holds_its_own_object():
    m = SceneModel()
    orange, black = ArmScene(m, "orange"), ArmScene(m, "black")
    m.update([box(None, (0.1, 0.0)), box(None, (-0.1, 0.0))])
    a, b = m.all()
    orange.attach(a, np.eye(4))
    assert orange.held["id"] == a.id and black.held is None
    black.attach(b, np.eye(4))
    assert black.held["id"] == b.id and orange.held["id"] == a.id
    assert m.changes()[1] == []                                           # both are MoveIt's attached objects, not world ones
    for _ in range(10):                                                   # the black looks, and sees neither box on the table
        black.update([], now=1e12)
    assert {o.id for o in m.all()} == {a.id, b.id}                        # what the orange holds is not forgotten by the black's looks
    orange.detach(base(0, (0.2, 0.0, 0.015)), 0.0)
    assert orange.held is None and black.held["id"] == b.id


def test_touch_is_per_arm():
    m = SceneModel()
    orange, black = ArmScene(m, "orange"), ArmScene(m, "black")
    orange.allow_touch("obj1", True)
    assert "obj1" in orange.touch and "obj1" not in black.touch


# ---------------------------------------------------------------- an arm looks at its own part of the table
def test_the_region_an_arm_looks_at_is_its_box_in_the_cell_frame():
    h = arm(base(90, (0.0, -0.4, 0.0)))
    (x0, x1), (y0, y1) = SceneMixin._region(h)
    assert (x0, x1) == pytest.approx((-0.25, 0.25)) and (y0, y1) == pytest.approx((-0.45, -0.05))
    (x0, x1), (y0, y1) = SceneMixin._region(arm())
    assert (x0, x1) == pytest.approx((-0.05, 0.35)) and (y0, y1) == pytest.approx((-0.25, 0.25))


# ---------------------------------------------------------------- grasps approach from the arm's own side
def test_a_grasp_pose_leans_towards_its_own_base():
    from rua_agent.assist import tool_pose
    T_wb = base(-90, (0.0, 0.4, 0.0))                   # the SO-101's side of the cell, facing -y
    T = tool_pose([0.0, 0.1, 0.03], 60, np.array([1.0, 0.0, 0.0]), T_wb)
    assert T[:3, 3] == pytest.approx([0.0, 0.1, 0.03])
    assert T[:2, 2] / np.linalg.norm(T[:2, 2]) == pytest.approx([0.0, -1.0], abs=1e-6)   # the approach points away from that base
    assert abs(T[:3, 0] @ [1.0, 0.0, 0.0]) == pytest.approx(1.0, abs=1e-6)              # the jaws close along the cell's x, as asked
    assert tool_pose([0.2, 0.0, 0.03], 60, np.array([0.0, 1.0, 0.0])) == pytest.approx(tool_pose([0.2, 0.0, 0.03], 60, np.array([0.0, 1.0, 0.0]), np.eye(4)))


# ---------------------------------------------------------------- what the cell changes in an arm's own config
def test_the_cell_can_override_parts_of_an_arms_config():
    from rua_agent.harness import merged
    cfg = {"max_speed": 0.5, "perception": {"scene": {"rgb_topic": "/camera/camera/color/image_raw", "depth_topic": "/d"}, "wrist": {"rgb_topic": "/w"}, "segmenter": "sam3"}}
    out = merged(cfg, {"perception": {"wrist": None, "scene": {"rgb_topic": "/d435f/camera/color/image_raw"}}})
    assert out["perception"]["wrist"] is None                       # left out in the cell
    assert out["perception"]["scene"] == {"rgb_topic": "/d435f/camera/color/image_raw", "depth_topic": "/d"}   # one key changed, the rest kept
    assert out["perception"]["segmenter"] == "sam3" and out["max_speed"] == 0.5
    assert merged(cfg, None) == cfg and cfg["perception"]["wrist"] == {"rgb_topic": "/w"}                      # the arm's own config is not touched


# ---------------------------------------------------------------- the arm's outline covers its tag mount
def test_the_arms_outline_reaches_its_calibrated_tag():
    """5 Dec, the cell: the plate on the back of the black's wrist camera, with its tag, stuck out of the arm's outline and
    perception measured it as a 12 cm grey box standing in front of the arm. The calibration knows where the tag is."""
    frames = {"a": base(0, (0, 0, 0.1)), "b": base(0, (0, 0, 0.2)), "grip": base(0, (0.05, 0, 0.2)), "tcp": base(0, (0.15, 0, 0.2))}
    h = arm(cfg_name="x", arm=SimpleNamespace(pose=lambda q, offsets=None, links=None: frames if links else frames["tcp"], links=list(frames)))
    h.cfg.update(capsule_links=["a", "b", "grip", "tcp"])
    h.T_tcp_marker = base(0, (-0.08, 0.0, 0.05))         # 8 cm behind the tool point, 5 cm above it
    caps = SceneMixin.capsules(h, {})
    assert [c[3] for c in caps] == ["b", "grip", "gripper", "tag mount"]
    p0, p1, r, _ = caps[-1]
    assert p0 == pytest.approx([0.05, 0, 0.2]) and p1 == pytest.approx([0.07, 0.0, 0.25]) and r >= 0.025
    h.T_tcp_marker = None                                # not calibrated: no guess
    assert [c[3] for c in SceneMixin.capsules(h, {})] == ["b", "grip", "gripper"]
