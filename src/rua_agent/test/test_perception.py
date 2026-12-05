"""Perception on the practice world (no ROS needed): boxes found, measured and tracked."""

import math

import numpy as np

from rua_agent.perception import boxes as P
from rua_agent.perception.camera import height_map
from rua_agent.scene_model import SceneModel
from rua_agent.simworld import SimWorld

WS = ((0.03, 0.45), (-0.35, 0.35))


def world(depth="d435", **kw):
    w = SimWorld(seed=3, depth=depth, **kw)
    w.add_box("red", "red", (0.03, 0.03, 0.03), (0.22, 0.08), yaw_deg=20)
    w.add_box("green", "green", (0.07, 0.03, 0.025), (0.28, -0.08), yaw_deg=-40)
    w.add_box("blue", "blue", (0.05, 0.05, 0.02), (0.15, -0.10), yaw_deg=10)
    w.add_box("grey", "grey", (0.04, 0.04, 0.04), (0.30, 0.12), yaw_deg=0)
    return w


def look(w, tracker=None, masks=(), use_depth=True):
    T = w.T_world_cam_believed
    hm = height_map(w.depth(), w.model, T) if use_depth else None
    dets, _ = P.perceive(w.rgb(), w.model, T, 0.0, w.capsules, WS, height_map=hm, masks=masks)
    if tracker is not None:
        tracker.update(dets)
    return dets


def nearest(dets, b):
    return min(dets, key=lambda d: np.hypot(*(d.center[:2] - b.xy)))


def test_depth_clears_an_overlarge_arm_outline_but_unknown_depth_keeps_it():
    from rua_agent.perception import geom
    w = world()
    Tcb = geom.inv(w.T_world_cam)
    caps = [(np.array([0.18, 0.0, 0.25]), np.array([0.25, 0.0, 0.25]), 0.04, "gripper")]
    plain = P.arm_mask(w.model, Tcb, caps, w.rgb().shape, 20)
    assert plain.any()
    hm = np.full(plain.shape, 0.03)
    cleared = P.arm_mask(w.model, Tcb, caps, w.rgb().shape, 20, height_map=hm, table_z=0.0)
    assert not cleared.any()
    for value in (np.nan, 0.25):
        hm[:] = value
        assert np.array_equal(P.arm_mask(w.model, Tcb, caps, w.rgb().shape, 20, height_map=hm, table_z=0.0), plain)


def test_boxes_are_found_and_measured():
    w = world()
    dets = look(w)
    assert len(dets) == 4, [d.label for d in dets]
    for b in w.boxes:
        d = nearest(dets, b)
        assert np.hypot(*(d.center[:2] - b.xy)) < 0.008, (b.id, d.center, b.xy)   # camera calibration error included
        assert abs(d.size[2] - b.size[2]) < 0.004, (b.id, d.size)
        assert abs(max(d.size[:2]) - max(b.size[:2])) < (0.012 if b.id == "grey" else 0.006), (b.id, d.size)


def test_grey_needs_depth_or_a_mask():
    w = world()
    assert len(look(w, use_depth=False)) == 3                     # colour alone misses the grey cube
    g = next(b for b in w.boxes if b.id == "grey")
    from rua_agent.perception.boxes import Obj, box_mask
    from rua_agent.perception import geom
    o = Obj("", "", (0, 0, 0), np.array([*g.xy, 0.02]), np.array(g.size), math.degrees(g.yaw), 0.0)
    mask = box_mask(w.model, geom.inv(w.T_world_cam), o, (720, 1280))  # what a segmenter would hand over
    dets = look(w, masks=[mask])
    d = nearest(dets, g)
    assert len(dets) == 4 and abs(max(d.size[:2]) - 0.04) < 0.005, d.size  # a mask's outline is sharper than depth's


def test_ids_persist_and_still_boxes_settle():
    w, t = world(), SceneModel()
    look(w, t)
    ids = {o.id: o.center.copy() for o in t.all()}
    spread = {i: [] for i in ids}
    for _ in range(5):
        look(w, t)
        assert set(o.id for o in t.all()) == set(ids)
        for o in t.all():
            spread[o.id].append(o.center[:2].copy())
    assert max(np.std(v, axis=0).max() for v in spread.values()) < 0.0015
    red = next(b for b in w.boxes if b.id == "red")
    rid = min(t.all(), key=lambda o: np.hypot(*(o.center[:2] - red.xy))).id
    red.xy = (0.20, 0.02)                                         # someone moves it: same id, new place at once
    look(w, t)
    assert np.hypot(*(t.get(rid).center[:2] - red.xy)) < 0.008
