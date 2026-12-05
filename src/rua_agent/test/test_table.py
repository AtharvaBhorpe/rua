"""The table in MoveIt's scene: a slab every arm must avoid, except the base that stands on it."""
from types import SimpleNamespace

from moveit_msgs.msg import CollisionObject

from rua_agent.scene import SceneMixin


def test_the_arms_base_may_touch_the_table():      # 5 Dec: the real SO-101's base_link met the slab, and nothing could be planned
    calls = []
    h = SimpleNamespace(in_cell=False, shared=None, cfg={"table_z": 0.0}, _co=lambda o: CollisionObject(id=o.id),
                        ros=SimpleNamespace(apply_scene=lambda s: calls.append("table added"),
                                            set_allowed=lambda name, links, ok: calls.append((name, links, ok))))
    h._table_links = lambda: SceneMixin._table_links(h)
    SceneMixin._add_table(h)
    assert calls == ["table added", ("table", ["base_link"], True)]


def test_the_links_that_stand_on_the_table_may_touch_it():
    """5 Dec, the cell: the black's calibration puts its base 12.5 mm into the table, so its first link (it turns about the
    vertical: it never comes nearer the table) met the slab and every plan was refused. A config names those links."""
    calls = []
    h = SimpleNamespace(in_cell=False, shared=None, cfg={"table_z": 0.0, "table_links": ["base_link", "Joint_01_1"]}, _co=lambda o: CollisionObject(id=o.id))
    h._table_links = lambda: SceneMixin._table_links(h)
    h.ros = SimpleNamespace(apply_scene=lambda s: None, set_allowed=lambda name, links, ok: calls.append((name, links, ok)))
    SceneMixin._add_table(h)
    assert calls == [("table", ["base_link", "Joint_01_1"], True)]
