"""Perception on a real picture: the D435f above the SO-101, 5 Dec 2026, a pink 30 mm cube with one white, tagged side on
the table and a pale teal block on the board. The reference for the pink cube is its top face as the depth camera measures
it (centre 240, -16 mm). The colour-only fit had it at 243, -25 and 36 x 24 mm: the jaws came down on the cube."""
from pathlib import Path

import cv2
import numpy as np
import pytest

from rua_agent.perception import boxes as P
from rua_agent.perception.camera import CameraModel, height_map

F = np.load(Path(__file__).parent / "data" / "so101_two_cubes.npz")
IMG = cv2.imdecode(F["rgb_png"], cv2.IMREAD_COLOR)
DEPTH = np.where(F["depth_mm"] > 0, F["depth_mm"] / 1000.0, np.nan)
MODEL = CameraModel(F["K"], F["dist"], (IMG.shape[1], IMG.shape[0]))
T, TZ = F["T_base_cam"], float(F["table_z"])
TOP_CENTRE = np.array([0.240, -0.016])


def perceive(masks=()):
    dets, _ = P.perceive(IMG, MODEL, T, TZ, [], ((-0.2, 0.6), (-0.4, 0.4)), height_map=height_map(DEPTH, MODEL, T, TZ), masks=masks)
    return dets


def near(dets, xy, r=0.03):
    return [o for o in dets if np.hypot(*(o.center[:2] - xy)) < r and o.size[2] > 0.015]


def test_a_cube_with_a_white_side_is_measured_whole_from_colour_and_depth():
    (o,) = near(perceive(), TOP_CENTRE)
    assert np.hypot(*(o.center[:2] - TOP_CENTRE)) < 0.006
    assert min(o.size[:2]) > 0.027 and abs(o.size[2] - 0.030) < 0.003


def test_local_table_bias_is_not_an_object():
    # Stereo depth reads this bare table >15 mm high in places, but only 5–7 mm
    # above its neighbours. Those streaks used to become 6–14 cm grey boxes.
    dets = perceive()
    assert near(dets, TOP_CENTRE)
    assert not any(P.colour_name(o.color[::-1]) == "grey" for o in dets)


def test_a_region_cut_off_by_the_camera_cannot_add_a_whole_box():
    from rua_agent.scene_model import SceneModel
    mask = np.zeros(IMG.shape[:2], bool)
    mask[260:300, :25] = True
    dets = perceive([mask])
    clipped = [o for o in dets if P.colour_name(o.color[::-1]) == "grey"]
    assert clipped and all(o.occluded for o in clipped)
    scene = SceneModel()
    scene.update(dets)
    assert not any(P.colour_name(o.color[::-1]) == "grey" for o in scene.all())


def test_sam3_finds_both_cubes_and_the_pink_one_where_depth_says():
    from rua_agent.perception import sam
    found = sam.segment_text(IMG, ["cube"])
    if found is None:
        pytest.skip("SAM 3 needs torch, a GPU and its weights")
    dets = perceive([m for m, _, _ in found])
    (o,) = near(dets, TOP_CENTRE)
    assert np.hypot(*(o.center[:2] - TOP_CENTRE)) < 0.006 and min(o.size[:2]) > 0.027
    assert near(dets, np.array([0.33, -0.08]), 0.04), "the pale teal block on the board"


def test_the_arm_overhead_does_not_hide_a_cube_far_below_it():
    # 5 Dec: at `ready` the gripper's outline (4 cm, about 50 px at that distance) covered the pink cube in the picture,
    # 17 cm below it, and the cube was not seen at all
    links = [[0, 0, 0], [0.039, 0, 0.062], [0.069, -0.018, 0.117], [-0.046, -0.018, 0.13], [-0.021, -0.018, 0.263],
             [0.04, 0, 0.256], [0.143, 0, 0.246]]   # the SO-101's links at `ready`, from its transforms
    caps = [(np.array(a), np.array(b), 0.028, "link") for a, b in zip(links, links[1:])]
    caps[-1] = (*caps[-1][:2], 0.04, "gripper")
    from rua_agent.perception import sam
    for masks in ((), [m for m, _, _ in sam.segment_text(IMG, ["cube"]) or []]):
        dets, _ = P.perceive(IMG, MODEL, T, TZ, caps, ((-0.2, 0.6), (-0.4, 0.4)), height_map=height_map(DEPTH, MODEL, T, TZ), masks=masks)
        (o,) = near(dets, TOP_CENTRE)
        assert not o.occluded, "a new object flagged 'partly hidden by the arm' is never added to the scene"


def test_an_arm_outline_right_over_the_cube_but_20_cm_above_it_does_not_hide_it():
    # depth shows the table and the cube under that outline, not the arm: the arm model is generous (4 cm round the
    # gripper), and from an oblique camera an arm high up covers things far below it in the picture
    over = [(np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, 0.1]), 0.028, "base"),   # the base stands on the table: no help from depth there
            (np.array([0.20, -0.016, 0.25]), np.array([0.28, -0.016, 0.25]), 0.04, "gripper")]
    from rua_agent.perception import sam
    for masks in ((), [m for m, _, _ in sam.segment_text(IMG, ["cube"]) or []]):
        dets, _ = P.perceive(IMG, MODEL, T, TZ, over, ((-0.2, 0.6), (-0.4, 0.4)), height_map=height_map(DEPTH, MODEL, T, TZ), masks=masks)
        (o,) = near(dets, TOP_CENTRE)
        assert not o.occluded and np.hypot(*(o.center[:2] - TOP_CENTRE)) < 0.006
