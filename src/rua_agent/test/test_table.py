"""The table in MoveIt's scene: a slab every arm must avoid, except the base that stands on it."""
from types import SimpleNamespace

from moveit_msgs.msg import CollisionObject

from rua_agent.scene import SceneMixin


def test_the_arms_base_may_touch_the_table():      # 5 Dec: the real SO-101's base_link met the slab, and nothing could be planned
    calls = []
    h = SimpleNamespace(in_cell=False, shared=None, cfg={"table_z": 0.0}, _co=lambda o: CollisionObject(id=o.id),
                        ros=SimpleNamespace(apply_scene=lambda s: calls.append("table added"),
                                            set_allowed=lambda name, links, ok: calls.append((name, links, ok))))
    SceneMixin._add_table(h)
    assert calls == ["table added", ("table", ["base_link"], True)]
