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
