"""The scene model (scene_model.py) without ROS: forgetting, the jaws, what things stand on, and what MoveIt is sent."""

import numpy as np
import pytest

from rua_agent.perception import geom
from rua_agent.perception.boxes import Obj
from rua_agent.rpc import HarnessError
from rua_agent.scene_model import SceneModel, stands_on


def box(xy, size=(0.03, 0.03, 0.03), bottom=0.0, yaw=0.0, id="", source="perception"):
    s = np.array(size, float)
    return Obj(id, "red", (220, 40, 40), np.array([*xy, bottom + s[2] / 2]), s, yaw, bottom, source=source)


def test_a_forgotten_object_is_not_added_again_by_perception():
    m = SceneModel()
    m.update([box((0.2, 0.0))], now=10.0)
    [o] = m.all()
    m.forget(o.id)
    m.update([box((0.2, 0.0))], now=11.0)
    assert m.all() == []
    m.update([box((0.3, 0.1))], now=12.0)                 # elsewhere it is something new
    assert [o.id for o in m.all()] == ["obj2"]
    with pytest.raises(HarnessError, match="unknown object"):
        m.forget("obj1")


def test_forgetting_without_block_lets_perception_see_that_place_again():
    m = SceneModel()                                      # define_object(replace=[...]): a cube carried there later must be seen
    m.update([box((0.2, 0.0))], now=10.0)
    m.forget("obj1", block=False)
    m.update([box((0.2, 0.0))], now=11.0)
    assert [o.id for o in m.all()] == ["obj2"]


def test_an_agent_object_replaces_what_perception_had_there():
    m = SceneModel()
    m.update([box((0.2, 0.0)), box((0.3, 0.1))], now=10.0)
    m.add(box((0.201, 0.0), id="cube", source="agent"))
    assert sorted(o.id for o in m.all()) == ["cube", "obj2"]
    m.update([box((0.2, 0.0)), box((0.3, 0.1))], now=11.0)  # and perception does not bring it back as well
    assert sorted(o.id for o in m.all()) == ["cube", "obj2"]


def test_attach_carry_and_detach_onto_what_is_under_it():
    m = SceneModel()
    m.add(box((0.2, 0.0), size=(0.06, 0.06, 0.03), id="mat", source="agent"))
    m.add(box((0.3, 0.1), id="cube", source="agent"))
    cube = m.obj("cube")
    T_tcp = geom.make_T(None, [0.3, 0.1, 0.03])
    m.attach(cube, np.linalg.inv(T_tcp) @ geom.make_T(None, cube.center))
    assert m.held["id"] == "cube" and cube.state == "held"
    with pytest.raises(HarnessError, match="in the jaws"):
        m.forget("cube")
    assert m.carry(geom.make_T(None, [0.2, 0.0, 0.1])) is cube and np.allclose(cube.center, [0.2, 0.0, 0.085])
    m.detach(geom.make_T(None, [0.2, 0.0, 0.065]), table_z=0.0)  # let go 0.5 cm over the mat: it stands on the mat
    assert m.held is None and cube.on == "mat" and cube.state == "visible" and np.isclose(cube.bottom_z, 0.03)
    m.attach(cube, np.linalg.inv(T_tcp) @ geom.make_T(None, [0.3, 0.1, 0.015]))
    m.detach(geom.make_T(None, [0.32, 0.1, 0.05]), table_z=0.0)  # over nothing: on the table
    assert cube.on is None and cube.bottom_z == 0.0 and np.isclose(cube.center[2], 0.015)
    m.attach(cube, np.linalg.inv(T_tcp) @ geom.make_T(None, [0.3, 0.1, 0.015]))
    m.detach(geom.make_T(None, [0.2, 0.0, 0.1]), table_z=None)  # in the air, over the mat: another arm holds it there
    assert cube.on is None and np.isclose(cube.center[2], 0.085) and m.held is None


def test_what_it_stands_on_is_the_highest_top_it_is_over_and_not_above_it():
    low, high, far = "low", "high", "far"
    others = [(low, (0.2, 0.0), (0.1, 0.1, 0.02), 0.02), (high, (0.2, 0.0), (0.04, 0.04, 0.05), 0.05), (far, (0.4, 0.0), (0.04, 0.04, 0.2), 0.2)]
    assert stands_on((0.2, 0.0), 0.06, others) == high
    assert stands_on((0.2, 0.0), 0.025, others) == low     # the taller one's top is more than 2 cm above its underside
    assert stands_on((0.24, 0.0), 0.06, others) == low     # past the taller one's footprint
    assert stands_on((0.3, 0.2), 0.06, others) is None     # the table


def test_what_moveit_lacks_is_reported_once_and_only_past_the_thresholds():
    m = SceneModel()
    m.add(box((0.2, 0.0), id="a", source="agent"))
    m.add(box((0.3, 0.1), id="b", source="agent"))
    gone, changed = m.changes()
    assert gone == [] and [o.id for o in changed] == ["a", "b"]
    assert m.changes() == ([], [])                            # nothing new: nothing to send
    a = m.obj("a")
    a.center[0] += 0.003                                      # under MOVED_M (4 mm)
    a.yaw_deg += 3.0                                          # under MOVED_DEG (4 deg)
    assert m.changes() == ([], [])
    a.center[0] += 0.002                                      # 5 mm from what MoveIt has
    assert [o.id for o in m.changes()[1]] == ["a"] and m.changes() == ([], [])
    m.obj("b").yaw_deg += 5.0
    assert [o.id for o in m.changes()[1]] == ["b"]
    m.allow_touch("b", True)
    m.forget("b")
    assert m.changes() == (["b"], []) and "b" not in m.touch  # taken out of MoveIt, and the touch with it


def test_the_held_object_is_moveits_attached_one_not_a_world_object():
    m = SceneModel()
    m.add(box((0.2, 0.0), id="a", source="agent"))
    m.changes()
    a = m.obj("a")
    m.attach(a, np.eye(4))
    m.carry(geom.make_T(None, [0.2, 0.0, 0.1]))
    assert m.changes() == ([], [])                            # MoveIt took its world copy away when it attached it
    m.detach(geom.make_T(None, [0.2, 0.0, 0.016]), table_z=0.0)
    assert [o.id for o in m.changes()[1]] == ["a"]            # back in the world: sent again


def test_clear_keeps_what_moveit_has_so_the_next_changes_take_it_out():
    m = SceneModel()
    m.update([box((0.2, 0.0))], now=10.0)
    m.changes()
    m.clear()
    assert m.all() == [] and m.changes() == (["obj1"], [])
