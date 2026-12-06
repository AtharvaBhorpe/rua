"""Offline tests for the LiDAR proximity sensor source (lidar.py)."""

import time
from pathlib import Path

import numpy as np
import pytest

from rua_agent.lidar import (
    LidarMonitor,
    MockLidarSource,
    build_lidar_monitor,
    classify_distance,
    detect_intrusion,
    load_background,
)
from rua_agent.scene import HarnessError


def test_classify_distance_bands():
    assert classify_distance(None) == (None, 1.0)
    assert classify_distance(0.80) == (None, 1.0)
    assert classify_distance(0.55) == ("FAR", 0.65)
    assert classify_distance(0.40) == ("NEAR", 0.35)
    assert classify_distance(0.25) == ("CRITICAL", 0.0)


def test_detect_intrusion_filters_background_and_finds_nearest():
    n = 720
    angles = np.deg2rad(np.arange(n) * 0.5)
    baseline = np.full(n, 0.50)
    cloud = np.column_stack((baseline * np.cos(angles), baseline * np.sin(angles)))

    # Static scene matches baseline -> clear
    assert detect_intrusion(baseline.copy(), angles, baseline=baseline, background_cloud=cloud) is None

    # Closer object at bin 10 (0.35 m < 0.50 - 0.12) -> detected at 0.35 m
    ranges = baseline.copy()
    ranges[10] = 0.35
    assert detect_intrusion(ranges, angles, baseline=baseline, background_cloud=cloud) == pytest.approx(0.35)

    # Unknown baseline bin within max_range and outside cloud -> detected
    baseline_unk = baseline.copy()
    baseline_unk[20] = np.nan
    ranges_unk = baseline.copy()
    ranges_unk[20] = 0.25
    assert detect_intrusion(ranges_unk, angles, baseline=baseline_unk, background_cloud=cloud) == pytest.approx(0.25)


def test_load_shipped_background():
    bg_path = Path(__file__).resolve().parents[1] / "config" / "lidar" / "background.npz"
    ref, cloud = load_background(bg_path)
    assert ref.shape == (720,)
    assert cloud.ndim == 2 and cloud.shape[1] == 2 and len(cloud) > 0


def test_monitor_scales_speed_blocks_and_stops_on_critical():
    stops = []
    src = MockLidarSource(distance_m=0.55)
    mon = LidarMonitor(src, stop_on_critical=True, on_stop=lambda: stops.append(1), poll_s=0.01)
    try:
        assert mon.status()["band"] == "FAR"
        assert mon.speed_scale() == pytest.approx(0.65)

        src.set_distance(0.40)
        assert mon.status()["band"] == "NEAR"
        assert mon.speed_scale() == pytest.approx(0.35)

        src.set_distance(0.20)
        with pytest.raises(HarnessError, match="CRITICAL"):
            mon.speed_scale()
        time.sleep(0.05)
        assert len(stops) == 1

        # Clearing and re-entering CRITICAL triggers stop once per entry
        src.set_distance(0.80)
        time.sleep(0.03)
        assert mon.speed_scale() == 1.0
        src.set_distance(0.15)
        time.sleep(0.05)
        assert len(stops) == 2
    finally:
        mon.close()


def test_build_lidar_monitor():
    assert build_lidar_monitor({}) is None
    assert build_lidar_monitor({"lidar": {"backend": "none"}}) is None
    mon = build_lidar_monitor({"lidar": {"backend": "mock", "distance_m": 0.45, "stop_on_critical": False}})
    assert mon is not None
    assert mon.status()["band"] == "NEAR"
    mon.close()


def test_front_only_ignores_the_rear_half():
    import numpy as np
    from rua_agent.lidar import detect_intrusion
    aa = np.deg2rad(np.arange(720) * 0.5)
    rear, front = np.full(720, np.nan), np.full(720, np.nan)
    rear[660] = 0.17    # 330 deg: behind the lidar
    front[360] = 0.25   # 180 deg: the table side
    f = (0.9996, -0.0273)
    assert detect_intrusion(rear, aa) == 0.17 and detect_intrusion(rear, aa, front=f) is None
    assert detect_intrusion(front, aa, front=f) == 0.25


def test_alarm_follows_the_zone(tmp_path, monkeypatch):
    """The repo's alarm: a sound when the zone changes, none while it lasts (until the interval), silence when clear."""
    import time
    from rua_agent import lidar as L
    played = []
    monkeypatch.setattr(L.shutil, "which", lambda _: "/usr/bin/paplay")
    monkeypatch.setattr(L.subprocess, "Popen", lambda cmd, **k: played.append(Path(cmd[1]).name) or type("P", (), {"poll": lambda s: 0, "terminate": lambda s: None})())
    for n in L.SOUND_FILES.values():
        L.make_alarm("FAR", tmp_path / n)
    src = L.MockLidarSource(distance_m=None)
    m = L.LidarMonitor(src, sounds=L.load_alarm_sounds(tmp_path), poll_s=0.01)
    for d in (0.55, 0.40, 0.20, None, 0.55):
        src.set_distance(d); time.sleep(0.15)
    m.close()
    assert played == ["far_kazoo_kid.wav", "near_gandalf.wav", "critical_andreas.wav", "far_kazoo_kid.wav"], played


def test_view_gives_the_twin_the_table_half_and_what_is_new():
    from rua_agent.lidar import _ScanSource
    src = _ScanSource()
    src.baseline, src.background_cloud, src.max_range, src.change_tol, src.background_tol = None, np.array([[-0.5, 0.0]]), 0.6, 0.12, 0.055
    src.front = (1.0, 0.0)   # the table side is -x
    aa = np.deg2rad(np.arange(720) * 0.5)
    rr = np.full(720, np.nan)
    rr[360], rr[400], rr[0] = 0.5, 0.25, 0.2   # 180 deg: the background; 200 deg: a hand; 0 deg: behind, ignored
    src.reading = lambda: (src._hits(rr, aa), 0.01, None)
    mon = LidarMonitor(src)
    mon.pose = {"R": [[0, 1], [1, 0]], "translation": [0.1, 0.2], "z": 0.03}
    v = mon.view()
    assert v["band"] == "CRITICAL" and v["pose"] == mon.pose and v["front"] == [1.0, 0.0]
    assert v["points"] == [[-0.5, 0.0]] and v["hits"] == [[-0.235, -0.086]]
    assert [z[0] for z in v["zones"]] == ["CRITICAL", "NEAR", "FAR"]


def test_calibration_puts_the_repo_fit_in_the_cell(monkeypatch):
    import importlib.util
    monkeypatch.setenv("MPLBACKEND", "Agg")
    spec = importlib.util.spec_from_file_location("lidar_calibrate", Path(__file__).resolve().parents[3] / "scripts/lidar_calibrate.py")
    cal = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cal)
    rot = np.array([[0.0, 1.0], [1.0, 0.0]])           # the lidar in the table, mirrored as the repo's saved fit
    shift = np.array([0.397, 0.705])
    src = (cal.TARGETS - shift) @ rot.T                  # what the lidar reads at the two spots (table = lidar @ rot + shift)
    rot2, shift2, rms = cal.fit(src, cal.TARGETS)
    assert np.allclose(rot2, rot) and np.allclose(shift2, shift) and rms < 1e-9
    th = np.radians(90)                                  # the table in the cell
    Rtc, ttc = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]]), np.array([0.3, -0.4])
    cells = cal.TARGETS @ Rtc.T + ttc
    Rtc2, ttc2, e = cal.table_in_cell(cal.TARGETS, cells)
    R, t = Rtc2 @ rot2.T, Rtc2 @ shift2 + ttc2           # as Calibration.click composes them
    assert e < 1e-9 and np.allclose(src @ R.T + t, cells)
