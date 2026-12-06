"""LiDAR proximity sensor source: distance bands slow down the next motion, and the nearest band stops a running one.

A demonstration proximity source (not a rated safety function), mirroring the three-zone
detection from lidar-proximity-alert-system (SLAMTEC RPLIDAR C1, 2-point background filtering).
Behind `LidarMonitor` sits a source returning `(ranges_m, angles_rad, age_s)` or a direct
distance reading: `RplidarSource` (rplidarc1 serial), `RosLidarSource` (LaserScan), or `MockLidarSource`.
"""

import asyncio
import json
import math
import shutil
import subprocess
import tempfile
import threading
import time
import wave
from pathlib import Path

import numpy as np

from .scene import HarnessError

DEFAULT_ZONES = (
    ("CRITICAL", 0.30, 0.0),   # <= 30 cm: stop running motion and block new ones
    ("NEAR", 0.48, 0.35),      # 30..48 cm: slow down to 35 %
    ("FAR", 0.60, 0.65),       # 48..60 cm: slow down to 65 %
)
N_BINS = 720
FRESH_S = 0.5
CHANGE_M = 0.12
BACKGROUND_TOL_M = 0.055


# The alarm of lidar_three_zone_alarm.py: a clip per zone, or its synthesized horn when the clip is not there.
SOUND_FILES = {"FAR": "far_kazoo_kid.wav", "NEAR": "near_gandalf.wav", "CRITICAL": "critical_andreas.wav"}
HORNS = {"FAR": (.22, .45, 130, 280, 1.4, 8), "NEAR": (.42, .62, 210, 470, .75, 13), "CRITICAL": (.65, .49, 260, 680, .55, 19)}   # amplitude, s, Hz low, Hz high, repeat s, tremolo Hz


def make_alarm(level, path):
    """The repo's industrial horn for `level`, written to `path` (wav)."""
    amplitude, duration, low, high, _, trem = HORNS[level]
    rate = 22050
    t = np.arange(int(rate * duration)) / rate
    f = low + (high - low) * (0.5 + 0.5 * np.cos(2 * np.pi * t / duration))
    phase = 2 * np.pi * np.cumsum(f) / rate
    tone = np.sin(phase) + .42 * np.sin(2 * phase) + .23 * np.sin(3 * phase) + .32 * np.sin(1.43 * phase) + .18 * np.sin(.5 * phase)
    envelope = np.minimum(1, t / .035) * np.minimum(1, (duration - t) / .045)
    signal = amplitude * np.tanh(1.4 * tone) * (.68 + .32 * np.sin(2 * np.pi * trem * t)) * envelope
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate)
        w.writeframes((signal * 32767).astype("<i2").tobytes())
    return str(path)


def load_alarm_sounds(sounds_dir=None):
    """({level: wav path}, {level: seconds between repeats}): a clip waits for its own length plus 0.5 s."""
    paths, intervals = {}, {}
    for level, h in HORNS.items():
        clip = Path(sounds_dir).expanduser() / SOUND_FILES[level] if sounds_dir else None
        if clip is not None and clip.exists():
            with wave.open(str(clip), "rb") as w:
                paths[level], intervals[level] = str(clip), max(w.getnframes() / float(w.getframerate()) + 0.5, h[4])
        else:
            paths[level], intervals[level] = make_alarm(level, Path(tempfile.gettempdir()) / f"rua_lidar_{level}.wav"), h[4]
    return paths, intervals


def classify_distance(distance_m, zones=DEFAULT_ZONES):
    """Return `(band, speed_scale)` for `distance_m` (None -> clear, scale 1.0)."""
    if distance_m is None or not math.isfinite(distance_m):
        return None, 1.0
    for name, radius_m, scale in sorted(zones, key=lambda z: z[1]):
        if distance_m <= radius_m:
            return name, float(scale)
    return None, 1.0


def load_background(path):
    """Load `background.npz` (`baseline`, `cloud`, `bins`, `version`) written by lidar_three_zone_alarm.py."""
    p = Path(path)
    with np.load(p, allow_pickle=False) as b:
        if int(b["version"]) != 1:
            raise ValueError(f"unsupported lidar background version {int(b['version'])}")
        ref = np.asarray(b["baseline"], dtype=float)
        cloud = np.asarray(b["cloud"], dtype=float)
        bins = int(b["bins"])
        if ref.shape != (bins,) or cloud.ndim != 2 or cloud.shape[1] != 2 or not len(cloud) or not np.isfinite(cloud).all():
            raise ValueError("invalid lidar background arrays")
    return ref, cloud


def detect_intrusion(ranges_m, angles_rad, *a, **k):
    """Nearest non-background return within `max_range` (m), or None when clear (see intrusion_mask)."""
    rr, hits = np.asarray(ranges_m, dtype=float), intrusion_mask(ranges_m, angles_rad, *a, **k)
    return float(np.min(rr[hits])) if hits.any() else None


def intrusion_mask(ranges_m, angles_rad, baseline=None, background_cloud=None, max_range=0.60,
                   change_tol=CHANGE_M, background_tol=BACKGROUND_TOL_M, front=None):
    """Which returns are new (not background) within `max_range` (m). `front` (fx, fy): only the half plane
    x*fx + y*fy <= 0 of the lidar's frame counts (the table side, as in lidar_front_zone_alarm.py); the rest is ignored."""
    rr = np.asarray(ranges_m, dtype=float)
    aa = np.asarray(angles_rad, dtype=float)
    candidates = np.isfinite(rr) & (rr > 0) & (rr <= max_range)
    if front is not None:
        candidates &= np.cos(aa) * front[0] + np.sin(aa) * front[1] <= 0
    if not candidates.any() or (baseline is None and background_cloud is None):
        return candidates

    indices = np.flatnonzero(candidates)
    matched = np.zeros(len(rr), dtype=bool)
    if background_cloud is not None and len(background_cloud):
        local = np.column_stack((rr[indices] * np.cos(aa[indices]), rr[indices] * np.sin(aa[indices])))
        for j in range(0, len(indices), 32):
            q = local[j:j + 32]
            dist2 = np.sum((q[:, None, :] - background_cloud[None, :, :]) ** 2, axis=2)
            matched[indices[j:j + 32]] = np.min(dist2, axis=1) <= background_tol ** 2

    if baseline is not None and len(baseline) == len(rr):
        known = np.isfinite(baseline)
        new = candidates & ~matched & known & (rr < baseline - change_tol)
        unk = candidates & ~matched & ~known
        hits = new | unk
    else:
        hits = candidates & ~matched
    return hits


class MockLidarSource:
    """In-memory LiDAR source for simulation and offline tests."""

    def __init__(self, distance_m=None):
        self._lock = threading.Lock()
        self._distance = distance_m
        self._updated = time.monotonic()

    def set_distance(self, distance_m):
        with self._lock:
            self._distance = None if distance_m is None else float(distance_m)
            self._updated = time.monotonic()

    def reading(self):
        with self._lock:
            return self._distance, time.monotonic() - self._updated, None

    def close(self):
        pass


class _ScanSource:
    front = None   # see intrusion_mask; build_lidar_monitor sets it from `front_only`
    scan = (np.zeros(0), np.zeros(0), np.zeros(0, bool))   # the last scan read: ranges, angles, which are new

    def _hits(self, rr, aa):
        hits = intrusion_mask(rr, aa, self.baseline, self.background_cloud, max_range=self.max_range,
                              change_tol=self.change_tol, background_tol=self.background_tol, front=self.front)
        self.scan = (rr, aa, hits)
        return float(np.min(rr[hits])) if hits.any() else None


class RplidarSource(_ScanSource):
    """SLAMTEC RPLIDAR C1 serial source (`rplidarc1`), matching lidar_three_zone_alarm.py."""

    def __init__(self, port="COM6", baudrate=460800, background_path=None, max_range=0.60,
                 change_tol=CHANGE_M, background_tol=BACKGROUND_TOL_M, fresh_s=FRESH_S):
        self.port, self.baudrate = port, int(baudrate)
        self.max_range, self.change_tol, self.background_tol, self.fresh_s = float(max_range), float(change_tol), float(background_tol), float(fresh_s)
        self.baseline, self.background_cloud = load_background(background_path) if background_path else (None, None)
        self._n = len(self.baseline) if self.baseline is not None else N_BINS
        self._angles = np.deg2rad(np.arange(self._n) * (360.0 / self._n))
        self._ranges = np.full(self._n, np.nan)
        self._timestamps = np.zeros(self._n)
        self._last = 0.0
        self._error = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def _worker(self):
        while not self._stop.is_set():   # a start right after an unclean stop can fail once (ValueError, 6 Dec): try again
            try:
                asyncio.run(self._scan())
            except Exception as exc:
                with self._lock:
                    self._error = repr(exc)
                self._stop.wait(1.0)

    async def _scan(self):
        from rplidarc1 import RPLidar  # optional hardware dependency
        lidar = RPLidar(self.port, self.baudrate)

        async def consume():
            while not self._stop.is_set():
                try:
                    s = await asyncio.wait_for(lidar.output_queue.get(), 0.2)
                except asyncio.TimeoutError:
                    continue
                a, r = s.get("a_deg"), s.get("d_mm")
                if a is None or not np.isfinite(a):
                    continue
                idx = int((a % 360.0) * (self._n / 360.0)) % self._n
                now = time.monotonic()
                valid = r is not None and np.isfinite(r) and r > 0
                with self._lock:
                    self._last, self._error = now, None
                    self._timestamps[idx] = now
                    self._ranges[idx] = r / 1000.0 if valid else np.nan
            lidar.stop_event.set()

        try:
            async with asyncio.TaskGroup() as tg:
                tg.create_task(consume())
                tg.create_task(lidar.simple_scan(make_return_dict=False))
        finally:
            lidar.stop_event.set()
            lidar.reset()

    def reading(self):
        now = time.monotonic()
        with self._lock:
            rr, tt, latest, err = self._ranges.copy(), self._timestamps.copy(), self._last, self._error
        if err or latest <= 0:
            return None, None if latest <= 0 else now - latest, err or "no scan received yet"
        age = now - latest
        if age > self.fresh_s:
            return None, age, f"stale scan ({age:.2f} s)"
        rr[now - tt >= self.fresh_s] = np.nan
        return self._hits(rr, self._angles), age, None

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2.0)


class RosLidarSource(_ScanSource):
    """ROS 2 `sensor_msgs/msg/LaserScan` source."""

    def __init__(self, node, topic="/scan", background_path=None, max_range=0.60,
                 change_tol=CHANGE_M, background_tol=BACKGROUND_TOL_M, fresh_s=FRESH_S):
        from sensor_msgs.msg import LaserScan
        self.topic = topic
        self.max_range, self.change_tol, self.background_tol, self.fresh_s = float(max_range), float(change_tol), float(background_tol), float(fresh_s)
        self.baseline, self.background_cloud = load_background(background_path) if background_path else (None, None)
        self._lock = threading.Lock()
        self._msg = None
        self._last = 0.0
        node.create_subscription(LaserScan, topic, self._on_scan, 1)

    def _on_scan(self, msg):
        with self._lock:
            self._msg = msg
            self._last = time.monotonic()

    def reading(self):
        now = time.monotonic()
        with self._lock:
            msg, latest = self._msg, self._last
        if msg is None:
            return None, None, f"no scan on {self.topic}"
        age = now - latest
        if age > self.fresh_s:
            return None, age, f"stale scan on {self.topic} ({age:.2f} s)"
        rr = np.asarray(msg.ranges, dtype=float)
        rr[(rr < msg.range_min) | (rr > msg.range_max)] = np.nan
        angles = msg.angle_min + np.arange(len(rr)) * msg.angle_increment
        return self._hits(rr, angles), age, None

    def close(self):
        pass


class LidarMonitor:
    """Wraps a LiDAR source: exposes status/speed_scale and optionally calls `on_stop` on CRITICAL."""

    def __init__(self, source, zones=DEFAULT_ZONES, stop_on_critical=True, on_stop=None, poll_s=0.05, sounds=None, muted=False):
        self.pose = None   # {R, translation, z} in the cell, for the twin: build_lidar_monitor reads it from `pose`
        self._sounds, self.muted = sounds, bool(muted)   # sounds: load_alarm_sounds(); muted may be flipped while running
        self._player, self._active, self._last_alarm = None, None, 0.0
        self.source = source
        self.zones = tuple((str(n), float(r), float(s)) for n, r, s in zones)
        self.stop_on_critical = bool(stop_on_critical)
        self._on_stop = on_stop
        self._poll_s = float(poll_s)
        self._stop_triggered = False
        self._stop_ev = threading.Event()
        self._watch_thread = None
        if (self.stop_on_critical and self._on_stop is not None) or sounds:
            self._watch_thread = threading.Thread(target=self._watch, daemon=True)
            self._watch_thread.start()

    def _watch(self):
        while not self._stop_ev.wait(self._poll_s):
            st = self.status()
            self._alarm(None if self.muted or not st["ok"] else st["band"])
            if st["band"] == "CRITICAL" and self.stop_on_critical and self._on_stop is not None:
                if not self._stop_triggered:
                    self._stop_triggered = True
                    try:
                        self._on_stop()
                    except Exception:
                        pass
            else:
                self._stop_triggered = False

    def _alarm(self, level):
        """As the repo: the zone's sound when the zone changes and again every interval; silence when clear or muted."""
        if not self._sounds:
            return
        now = time.monotonic()
        if level is not None and self._active == level and now - self._last_alarm < self._sounds[1][level]:
            return
        if level is None and self._active is None:
            return
        if self._player is not None and self._player.poll() is None:
            self._player.terminate()
        self._player, self._active, self._last_alarm = None, level, now
        player = shutil.which("pw-play") or shutil.which("paplay")   # paplay waits forever ([init]) when PulseAudio's saved default sink is gone (6 Dec)
        if level is not None and player:
            self._player = subprocess.Popen([player, self._sounds[0][level]], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def status(self):
        dist, age, err = self.source.reading()
        band, scale = classify_distance(dist, self.zones)
        return {
            "ok": err is None,
            "distance_m": None if dist is None else round(float(dist), 4),
            "band": band,
            "speed_scale": scale,
            "age_s": None if age is None else round(float(age), 3),
            "error": err,
            "muted": self.muted if self._sounds else None,   # None: this monitor has no alarm sounds
        }

    def view(self):
        """status() and what the twin draws: the zones, the lidar's `pose` in the cell ({R, translation, z}: cell xy =
        R @ lidar xy + translation, R a mirror as the C1 scans clockwise; None: not calibrated, scripts/lidar_calibrate.py),
        its table side `front`, and the last scan in its own frame: `points` and the new ones, `hits`."""
        st = self.status()
        rr, aa, hits = getattr(self.source, "scan", (np.zeros(0), np.zeros(0), np.zeros(0, bool)))
        f = getattr(self.source, "front", None)
        keep = np.isfinite(rr) & (rr > 0) & (rr <= 2 * max(r for _, r, _ in self.zones))   # ponytail: the table out to twice the far zone
        if f is not None:
            keep &= np.cos(aa) * f[0] + np.sin(aa) * f[1] <= 0
        xy = np.column_stack((rr * np.cos(aa), rr * np.sin(aa))).round(3)
        return {**st, "zones": [[n, r] for n, r, _ in self.zones], "pose": self.pose, "front": None if f is None else list(f),
                "points": xy[keep & ~hits].tolist(), "hits": xy[hits].tolist()}

    def speed_scale(self):
        st = self.status()
        if st["band"] == "CRITICAL" or st["speed_scale"] <= 0:
            raise HarnessError(f"lidar proximity CRITICAL ({st['distance_m'] * 100:.1f} cm): motion blocked until clear")
        return st["speed_scale"]

    def close(self):
        self._stop_ev.set()
        if self._watch_thread is not None:
            self._watch_thread.join(timeout=1.0)
        self._alarm(None)
        self.source.close()


def build_lidar_monitor(cfg, ros_node=None, on_stop=None, cfg_dir=None):
    """Build a `LidarMonitor` from `cfg['lidar']`, or return None when disabled."""
    lc = (cfg or {}).get("lidar") or {}
    backend = lc.get("backend", "none")
    if not backend or backend == "none":
        return None
    zones = tuple(tuple(z) for z in lc.get("zones", DEFAULT_ZONES))
    max_range = max(r for _, r, _ in zones)
    bg = lc.get("background")
    if bg and not Path(bg).is_absolute() and cfg_dir is not None:
        bg = str(Path(cfg_dir) / bg)
    kw = {
        "max_range": max_range,
        "change_tol": lc.get("change_tol_m", CHANGE_M),
        "background_tol": lc.get("background_tol_m", BACKGROUND_TOL_M),
        "fresh_s": lc.get("fresh_s", FRESH_S),
    }
    if backend == "rplidar":
        src = RplidarSource(port=lc.get("port", "COM6"), baudrate=lc.get("baudrate", 460800), background_path=bg, **kw)
    elif backend == "ros":
        if ros_node is None:
            raise HarnessError("lidar backend 'ros' requires an active ROS node")
        src = RosLidarSource(ros_node, topic=lc.get("topic", "/scan"), background_path=bg, **kw)
    elif backend == "mock":
        src = MockLidarSource(distance_m=lc.get("distance_m"))
    else:
        raise HarnessError(f"lidar backend must be rplidar, ros, mock or none, not {backend!r}")
    if lc.get("front_only"):   # the two-point calibration's rotation says which half is the table side
        cal = Path(lc["front_only"])
        R = json.loads((cal if cal.is_absolute() or cfg_dir is None else Path(cfg_dir) / cal).read_text())["R"]
        src.front = (R[0][1], R[1][1])
    mon = LidarMonitor(src, zones=zones, stop_on_critical=lc.get("stop_on_critical", True), on_stop=on_stop,
                        sounds=load_alarm_sounds(lc.get("sounds")) if lc.get("sound", True) else None, muted=lc.get("muted", False))
    pose = Path(lc.get("pose") or "")
    pose = pose if pose.is_absolute() or cfg_dir is None else Path(cfg_dir) / pose
    mon.pose = json.loads(pose.read_text()) if lc.get("pose") and pose.is_file() else None
    return mon
