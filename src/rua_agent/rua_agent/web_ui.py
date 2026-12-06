"""`rua web`: HTTP + WebSocket bridge serving the RUA blueprint 3D web UI against `rua serve`."""

import base64
import hashlib
import json
import math
import mimetypes
import os
import re
import signal
import struct
import subprocess
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
_PKG_RE = re.compile(r"package://([^/]+)/([^\s\"'<]+)")


def load_elevenlabs_config() -> dict | None:
    """Load ElevenLabs agent config from env (`ELEVENLABS_AGENT_ID`, `ELEVENLABS_API_KEY`) or `~/.rua/voice.json`."""
    agent_id = os.environ.get("ELEVENLABS_AGENT_ID", "").strip()
    api_key = os.environ.get("ELEVENLABS_API_KEY", "").strip()
    if agent_id:
        return {"agent_id": agent_id, "api_key": api_key} if api_key else {"agent_id": agent_id, "mode": "public"}
    cfg_path = Path(os.environ.get("RUA_WORKDIR", Path.home() / ".rua")) / "voice.json"
    try:
        cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
        if cfg.get("agent_id") and (cfg.get("mode") == "public" or cfg.get("api_key")):
            return cfg
    except (OSError, ValueError, AttributeError):
        pass
    return None


def elevenlabs_session(cfg: dict) -> dict:
    """Return `{agent_id}` for public agents or `{signed_url}` for private agents."""
    if cfg.get("mode") == "public" or not cfg.get("api_key"):
        return {"agent_id": cfg["agent_id"]}
    query = urllib.parse.urlencode({"agent_id": cfg["agent_id"]})
    req = urllib.request.Request(
        f"https://api.elevenlabs.io/v1/convai/conversation/get-signed-url?{query}",
        headers={"xi-api-key": cfg["api_key"], "Accept": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=8) as resp:
        return {"signed_url": json.load(resp)["signed_url"]}


def find_repo_root(start: Path | None = None) -> Path:
    here = (start or Path(__file__)).resolve()
    for p in [here, *here.parents]:
        if (p / "web").is_dir() and (p / "src").is_dir():
            return p
    return Path.cwd()


def rewrite_urdf_packages(urdf_xml: str) -> str:
    """Rewrite ROS `package://<pkg>/<rel>` URIs to `pkg/<pkg>/<rel>`: URDFLoader puts the URDF's own folder (/assets/) in
    front of every path that is not package://, so a path starting with /assets/ was asked for as /assets//assets/..."""
    return _PKG_RE.sub(lambda m: f"pkg/{m.group(1)}/{m.group(2)}", urdf_xml)


def _joint_id(name: str, fallback: int) -> int:
    if name.endswith("gripper") or name.endswith("jaw") or name == "rev_motor_08":
        return 8
    m = re.search(r"(\d+)$", name)
    return int(m.group(1)) if m else fallback


def extract_urdf_joints(urdf_xml: str) -> list[dict]:
    """Extract movable joints and their limits from a URDF string."""
    out = []
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError:
        return out
    idx = 0
    for j in root.findall("joint"):
        jtype = j.get("type", "")
        if jtype not in ("revolute", "continuous", "prismatic"):
            continue
        name = j.get("name", "")
        if not name or "_jaw_" in name or name in ("rev_motor_08_1", "rev_motor_08_2"):
            continue
        idx += 1
        lim = j.find("limit")
        lower = float(lim.get("lower", -3.14)) if lim is not None else -3.14
        upper = float(lim.get("upper", 3.14)) if lim is not None else 3.14
        out.append({"id": _joint_id(name, idx), "name": name, "lower": lower, "upper": upper})
    return out


def resolve_pkg_file(repo_root: Path, pkg: str, rel: str) -> Path | None:
    """Resolve a ROS package relative path inside `<repo_root>/src` safely."""
    src = (repo_root / "src").resolve()
    candidates = [
        src / pkg / rel,
        src / "elrobot" / pkg / rel,
        src / "so_arm101_pgripper" / "src" / pkg / rel,
        src / "so_arm101_pgripper" / rel,
    ]
    for cand in candidates:
        resolved = cand.resolve()
        try:
            resolved.relative_to(src)
        except ValueError:
            continue
        if resolved.is_file():
            return resolved
    return None


def _ee_from_T(T) -> dict:
    pos = [float(T[0][3]), float(T[1][3]), float(T[2][3])]
    approach = [float(T[0][2]), float(T[1][2]), float(T[2][2])]
    return {"pos": pos, "quat": [0.0, 0.0, 0.0, 1.0], "approach": approach}


MODE = "real"   # run(mode=...) sets it: "sim" for the practice world


def view_state_to_hello(v: dict, joint_meta: list[dict]) -> dict:
    return {
        "type": "hello",
        "version": 1,
        "mode": MODE,
        "urdf": "/assets/robot.urdf",
        "joints": joint_meta,
        "tools": [
            {"name": "home", "description": "Move arm to home pose", "input_schema": {}},
            {"name": "gripper", "description": "Open or close gripper", "input_schema": {}},
            {"name": "move_joints", "description": "Jog joints", "input_schema": {}},
        ],
        "gestures": [],
        "cameras": list((v.get("cams") or {}).keys()),
        "table_z": float(v.get("table_z", 0.0)),
        "events": [],
    }


def _make_joint_state(meta: dict, q_map: dict) -> dict:
    q = float(q_map.get(meta["name"], 0.0))
    return {
        "id": meta["id"],
        "name": meta["name"],
        "q": q,
        "q_goal": q,
        "lower": meta["lower"],
        "upper": meta["upper"],
        "tick": 2048,
        "current": 0,   # not reported by the harness: 0 = not known (the page shows a dash for the temperature)
        "load": 0,
        "temp": 0,
        "volt": 0,
        "torque": True,
        "error": 0,
    }


def view_state_to_state(v: dict, joint_meta: list[dict]) -> dict:
    q_map = v.get("q") or {}
    joints = [_make_joint_state(m, q_map) for m in joint_meta]
    jaw_max_mm = float(v.get("jaw_max", 0.052)) * 1000.0
    grip_open = float(v.get("gripper", 1.0) or 0.0)
    if math.isnan(grip_open):
        grip_open = 1.0
    gripper = {"open": grip_open, "width_mm": round(grip_open * jaw_max_mm, 1), "holding": bool(v.get("held"))}
    ee = _ee_from_T(v["tcp"]) if v.get("tcp") is not None else {"pos": [0.0, 0.0, 0.2], "quat": [0.0, 0.0, 0.0, 1.0], "approach": [0.0, 0.0, -1.0]}

    arms_out = None
    if v.get("arms"):
        arms_out = []
        for a in v["arms"]:
            prefix = f"{a['name']}_"
            arm_joints = [_make_joint_state(m, q_map) for m in joint_meta if m["name"].startswith(prefix)]
            a_open = float(a.get("gripper", 1.0) or 0.0)
            if math.isnan(a_open):
                a_open = 1.0
            a_jaw_mm = float(a.get("jaw_max", 0.052)) * 1000.0
            arms_out.append({
                "name": a["name"],
                "connected": True,
                "torque": True,
                "busy": False,
                "activity": "idle",
                "held": a.get("held"),
                "joints": arm_joints,
                "gripper": {"open": a_open, "width_mm": round(a_open * a_jaw_mm, 1), "holding": bool(a.get("held"))},
                "ee": _ee_from_T(a["tcp"]) if a.get("tcp") is not None else ee,
            })

    cams = []
    for name, c in (v.get("cams") or {}).items():
        sz = c.get("size") or [640, 480]
        cams.append({"name": name, "width": int(sz[0]), "height": int(sz[1]), "fps": 8.0, "age_ms": 40})

    last = v.get("last") or []
    activity = " ".join(str(x) for x in last[1:3]) if len(last) > 1 else "idle"

    out = {
        "type": "state",
        "t": time.time(),
        "mode": MODE,
        "connected": True,
        "calibrated": True,
        "torque": True,
        "busy": False,
        "activity": activity,
        "source": None,
        "joints": joints,
        "gripper": gripper,
        "ee": ee,
        "cameras": cams,
    }
    if arms_out is not None:
        out["arms"] = arms_out
    if v.get("lidar"):
        out["lidar"] = v["lidar"]   # the zones and the scan, drawn in the twin
    return out


def view_state_to_markers(v: dict, event_id: int) -> dict:
    markers = []
    for o in v.get("objects") or []:
        obb = o.get("obb") or {}
        c = obb.get("center") or [0.0, 0.0, 0.0]
        sz = obb.get("size") or [0.03, 0.03, 0.03]
        src = o.get("source", "cam")
        color = "#ff9d2e" if o.get("id") == v.get("held") else "#ffc916" if src == "agent" else "#3ce070"
        markers.append({
            "id": str(o.get("id", "obj")),
            "label": f"{o.get('id', 'obj')} {sz[2] * 1000:.0f}mm",
            "pos": [float(c[0]), float(c[1]), float(c[2])],
            "color": color,
            "kind": "target" if o.get("id") == v.get("held") else "object",
        })
    return {"type": "event", "id": event_id, "t": time.time(), "kind": "markers", "markers": markers}


def view_state_to_vision(v: dict, cam_name: str) -> dict:
    cam = (v.get("cams") or {}).get(cam_name)
    if not cam:
        return {"camera": cam_name, "width": 640, "height": 480, "seq": 0, "ms": 0, "layers": {"objects": [], "tags": []}}
    w, h = cam.get("size") or [640, 480]
    K = cam.get("K")
    T_wc = cam.get("T_world_cam")
    objs_out = []
    if K is not None and T_wc is not None:
        import numpy as np
        K_mat = np.asarray(K, dtype=float)
        T_cw = np.linalg.inv(np.asarray(T_wc, dtype=float))
        for o in v.get("objects") or []:
            obb = o.get("obb") or {}
            c = np.asarray(obb.get("center") or [0, 0, 0], dtype=float)
            sz = np.asarray(obb.get("size") or [0.03, 0.03, 0.03], dtype=float) / 2.0
            corners_w = np.array([c + [sx * sz[0], sy * sz[1], sz_ * sz[2]] for sx in (-1, 1) for sy in (-1, 1) for sz_ in (-1, 1)])
            corners_c = (T_cw[:3, :3] @ corners_w.T).T + T_cw[:3, 3]
            if np.all(corners_c[:, 2] <= 0.05):
                continue
            pts = corners_c[corners_c[:, 2] > 0.05]
            uv = (K_mat @ pts.T).T
            uv = uv[:, :2] / uv[:, 2:3]
            x0, y0 = np.min(uv, axis=0)
            x1, y1 = np.max(uv, axis=0)
            objs_out.append({
                "label": str(o.get("id", "obj")),
                "box": [float(x0), float(y0), float(x1 - x0), float(y1 - y0)],
                "score": 1.0,
            })
    # the shape the page reads (web/src/api/types.ts VisionFrame): it crashed on a reply without "layers"
    return {"camera": cam_name, "width": int(w), "height": int(h), "seq": int(time.time() * 10), "ms": 0, "layers": {"objects": objs_out, "tags": []}}


_SEND = threading.Lock()


def bridge_send(sock, data):
    """One writer at a time for every page socket: the poll loop and the task runner both send, and two frames written at
    once interleave (the browser then drops the connection's frames; a 12 kB state frame is not one write)."""
    with _SEND:
        sock.sendall(data)


def ws_encode_text(text: str) -> bytes:
    payload = text.encode("utf-8")
    n = len(payload)
    if n < 126:
        header = struct.pack("!BB", 0x81, n)
    elif n < 65536:
        header = struct.pack("!BBH", 0x81, 126, n)
    else:
        header = struct.pack("!BBQ", 0x81, 127, n)
    return header + payload


class _BridgeState:
    def __init__(self, repo_root: Path, hz: float = 10.0, perceive: bool = False):
        self.repo_root = repo_root
        self.hz = hz
        self.perceive = perceive
        self.lock = threading.Lock()
        self.latest_v: dict | None = None
        self.urdf_xml: str = ""
        self.joint_meta: list[dict] = []
        self.clients: set = set()
        self.event_id = 0
        self.last_markers_sig, self.last_markers_msg = "", None
        self.ep = None
        self.stop_event = threading.Event()
        self.tasks = TaskRunner(self)

    def emit(self, kind, **fields):
        """An event to every open page (web/src/api/types.ts)."""
        with self.lock:
            self.event_id += 1
            msg = ws_encode_text(json.dumps({"type": "event", "id": self.event_id, "t": time.time(), "kind": kind, **fields}))
            clients = list(self.clients)
        for sock in clients:
            try:
                bridge_send(sock, msg)
            except OSError:
                pass

    def chat(self, role, text, turn, final=True):
        self.emit("chat", role=role, text=text, turn_id=turn, final=final, via="text")

    def log(self, text):
        self.emit("log", level="info", text=text)

    def _connect(self):
        from .rpc import Remote
        return Remote(retries=1)

    def poll_loop(self):
        last_look = 0.0
        while not self.stop_event.is_set():
            if self.ep is None:
                try:
                    ep = self._connect()
                    v = ep.view_state(urdf=True)
                    urdf = rewrite_urdf_packages(v.get("urdf") or "")
                    jmeta = extract_urdf_joints(urdf)
                    with self.lock:
                        self.ep = ep
                        self.urdf_xml = urdf
                        self.joint_meta = jmeta
                        self.latest_v = v
                except Exception:
                    time.sleep(1.0)
                    continue

            t0 = time.time()
            look = self.perceive and (t0 - last_look > 0.5)
            try:
                v = self.ep.view_state(perceive=look)
                if look:
                    last_look = t0
            except Exception:
                with self.lock:
                    self.ep = None
                time.sleep(1.0)
                continue

            with self.lock:
                self.latest_v = v
                jmeta = self.joint_meta
                clients = list(self.clients)

            if clients:
                state_msg = ws_encode_text(json.dumps(view_state_to_state(v, jmeta)))
                markers_ev = view_state_to_markers(v, 0)
                sig = json.dumps(markers_ev["markers"], sort_keys=True)
                markers_msg = None
                if sig != self.last_markers_sig:
                    with self.lock:   # ids only go up, shared with emit(): the page drops an event whose id it has seen
                        self.event_id += 1
                        markers_ev["id"] = self.event_id
                    self.last_markers_sig = sig
                    markers_msg = self.last_markers_msg = ws_encode_text(json.dumps(markers_ev))
                dead = []
                for sock in clients:
                    try:
                        bridge_send(sock, state_msg)
                        if markers_msg:
                            bridge_send(sock, markers_msg)
                    except OSError:
                        dead.append(sock)
                if dead:
                    with self.lock:
                        for sock in dead:
                            self.clients.discard(sock)

            dt = time.time() - t0
            if dt < 1.0 / self.hz:
                time.sleep((1.0 / self.hz) - dt)


def manual_tool(ep, tool, args, speed=0.2):
    """The page's Manual buttons on the harness's own calls (`ep`: rpc.Remote). In a cell every call is for `args["arm"]`."""
    arm = args.get("arm")
    call = lambda name, *a, **k: ep.call(f"{arm}.{name}" if arm else name, *a, **k)   # noqa: E731
    if tool in ("home", "rest"):
        call("execute", call("plan_named", "ready" if tool == "home" else "rest", speed=speed)["id"])
        return f"{arm or 'arm'} at {tool}"
    if tool == "gripper":
        r = call("gripper", "open" if float(args.get("open", 1)) > 0.5 else "close")
        return f"jaws at {1000 * r.get('jaw_opening_m', 0):.0f} mm" + (", stopped on something" if r.get("stalled") else "")
    if tool == "move_joints":   # a jog: {joint name: step in rad} (the page also sends the step under the joint's number)
        q = call("observe")["q"]
        goal = {j: q[j] + math.degrees(float(d)) for j, d in (args.get("joints") or {}).items() if j in q}
        if not goal:
            raise ValueError(f"no joint of {arm or 'the arm'} among {sorted(args.get('joints') or {})}")
        call("execute", call("plan_joints", goal, speed=speed)["id"])
        return ", ".join(f"{j} {v:.0f} deg" for j, v in goal.items())
    raise ValueError(f"the page's '{tool}' has no call on this cell")


AGENT_RULES = (
    "This task was spoken or typed by the operator in the web UI and confirmed there. You drive the real cell through "
    "`./rua py '<python>'` only (code inline, no files); `cell` is preloaded. If `./rua py` reports a dropped or refused connection, run `./rua reset` once and try again. Do not look for people in the camera pictures "
    "before a motion: the lidar slows the arms when someone comes near and stops them in its last zone (the operator's decision, 6 Dec). "
    "Use only the orange and the so101: the black arm's calibration is 12 mm off, do not move it. Speeds at most 0.2. "
    "Use pick_verified for picks. If anything is refused or unclear, stop and report; never work around a refusal. "
    "BE FAST (a live demo): do the whole task in as few `./rua py` calls as you can, ideally one, e.g. "
    "`o = cell.so101; o.reperceive(); print([(x['id'], x['label'], x['obb']['center']) for x in cell.objects()])` then "
    "`print(o.pick_verified('obj6', speed=0.2)); print(o.place_verified([x, y, 0.0], speed=0.2)); o.home()`. "
    "This overrides CLAUDE.md's 'look before you move': do not draw plans on pictures, do not Read pictures and do not "
    "read source code unless a call failed. Keep thinking short. "
    "Answer in one or two short sentences: they are shown (and may be read aloud) to the operator."
)


class TaskRunner:
    """One task at a time, run by a headless Claude Code agent in agent/ (its CLAUDE.md is the cell's guide), its words sent
    to the page as chat events. STOP and interrupt kill it (its whole process group) before the arms are stopped."""

    def __init__(self, bridge):
        self.bridge, self.proc, self.lock, self.running = bridge, None, threading.Lock(), False
        self.session = None   # the agent's conversation: the next task resumes it (it knows the cell and the table already)

    def busy(self):
        return self.running   # from start() to the end of _run: also while the kernel starts, before there is a process

    def kill(self):
        with self.lock:
            p = self.proc
        if p is not None and p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            return True
        return False

    def _kernel(self):
        """`./rua py` needs the kernel: start one (its own process group) if none listens."""
        from multiprocessing.connection import Client
        from .rpc import KERNEL_ADDR, authkey
        for i in range(60):
            try:   # signed in, as `rua py` does: a bare connection fails the kernel's handshake and ends its accept loop
                Client(KERNEL_ADDR, authkey=authkey()).close()
                return
            except OSError:
                if i == 0:
                    subprocess.Popen([str(self.bridge.repo_root / "agent" / "rua"), "kernel"], cwd=self.bridge.repo_root / "agent",
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
                time.sleep(0.5)
        raise RuntimeError("the rua kernel did not start")

    def start(self, text, turn):
        with self.lock:
            if self.busy():
                raise RuntimeError("a task is still running: press STOP or wait")
            self.running = True
            self.bridge.chat("user", text, turn)
            threading.Thread(target=self._run, args=(text, turn), daemon=True).start()

    def _run(self, text, turn):
        say = lambda t, final=False: self.bridge.chat("assistant", t, turn, final)   # noqa: E731
        try:
            self._kernel()
            p = subprocess.Popen(
                ["claude", "-p", text, *(["--resume", self.session] if self.session else []),
                 "--output-format", "stream-json", "--verbose", "--append-system-prompt", AGENT_RULES,
                 "--allowedTools", "Bash(./rua py:*)", "Bash(./rua stop)", "Bash(./rua reset)", "Read"],
                cwd=self.bridge.repo_root / "agent", stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, start_new_session=True)
            with self.lock:
                self.proc = p
            last = ""
            for line in p.stdout:
                try:
                    m = json.loads(line)
                except ValueError:
                    continue
                if m.get("type") == "assistant":
                    for b in (m.get("message") or {}).get("content") or []:
                        if b.get("type") == "text" and b.get("text", "").strip():
                            last = b["text"].strip()
                            say(last)
                        elif b.get("type") == "tool_use":
                            cmd = str((b.get("input") or {}).get("command") or (b.get("input") or {}).get("file_path") or "")
                            self.bridge.log(f"{b.get('name')}: {cmd[:160]}")
                elif m.get("type") == "result":
                    last = str(m.get("result") or last or "done")
                    self.session = m.get("session_id") if not m.get("is_error") else None
            code = p.wait()
            if code != 0:
                self.session = None   # stopped or failed: the next task starts clean
            say(last if code == 0 else f"stopped ({'by STOP' if code < 0 else f'exit {code}'}). {last}", final=True)
        except Exception as e:   # no claude on PATH, no kernel, ...
            say(f"could not run the task: {e}", final=True)
        finally:
            self.running = False


def _make_handler(bridge: _BridgeState):
    dist_dir = (bridge.repo_root / "web" / "dist").resolve()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format, *args):
            return

        def _send_json(self, code: int, obj: dict):
            body = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self) -> dict:
            n = int(self.headers.get("Content-Length", "0") or "0")
            if n <= 0:
                return {}
            raw = self.rfile.read(n)
            try:
                return json.loads(raw.decode("utf-8"))
            except Exception:
                return {}

        def do_GET(self):
            path = urllib.parse.urlparse(self.path).path
            if path == "/ws" and self.headers.get("Upgrade", "").lower() == "websocket":
                self._handle_ws()
                return
            if path == "/assets/robot.urdf":
                with bridge.lock:
                    xml = bridge.urdf_xml
                if not xml:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "URDF not loaded yet")
                    return
                body = xml.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/xml; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path.startswith("/assets/pkg/"):
                parts = path[len("/assets/pkg/"):].split("/", 1)
                if len(parts) == 2:
                    file_path = resolve_pkg_file(bridge.repo_root, urllib.parse.unquote(parts[0]), urllib.parse.unquote(parts[1]))
                    if file_path:
                        self._serve_file(file_path)
                        return
                self.send_error(HTTPStatus.NOT_FOUND, "Package asset not found")
                return
            if path == "/api/voice/config":
                cfg = load_elevenlabs_config()
                self._send_json(200, {"configured": cfg is not None, "mode": ("public" if cfg and (cfg.get("mode") == "public" or not cfg.get("api_key")) else "private") if cfg else None})
                return
            if path.startswith("/api/camera/") and path.endswith("/stream.mjpg"):
                cam_name = urllib.parse.unquote(path[len("/api/camera/"):-len("/stream.mjpg")])
                self._serve_mjpeg(cam_name)
                return
            if path.startswith("/api/camera/") and path.endswith("/vision"):
                cam_name = urllib.parse.unquote(path[len("/api/camera/"):-len("/vision")])
                with bridge.lock:
                    v = bridge.latest_v
                self._send_json(200, view_state_to_vision(v or {}, cam_name))
                return

            rel = "index.html" if path == "/" else path.lstrip("/")
            candidate = (dist_dir / rel).resolve()
            try:
                candidate.relative_to(dist_dir)
            except ValueError:
                self.send_error(HTTPStatus.FORBIDDEN)
                return
            if not candidate.is_file():
                candidate = dist_dir / "index.html"
            if candidate.is_file():
                self._serve_file(candidate)
            else:
                msg = b"RUA web UI not built yet. Run: cd web && npm install && npm run build"
                self.send_response(200)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Length", str(len(msg)))
                self.end_headers()
                self.wfile.write(msg)

        def do_POST(self):
            path = urllib.parse.urlparse(self.path).path
            body = self._read_json()
            if path == "/api/voice/session":
                cfg = load_elevenlabs_config()
                if not cfg:
                    self._send_json(503, {"ok": False, "error": "ElevenLabs not configured (set ELEVENLABS_AGENT_ID or ~/.rua/voice.json)"})
                    return
                try:
                    self._send_json(200, elevenlabs_session(cfg))
                except (urllib.error.URLError, OSError, KeyError, ValueError) as e:
                    self._send_json(502, {"ok": False, "error": f"ElevenLabs session error: {e}"})
                return
            with bridge.lock:
                ep = bridge.ep
            if ep is None:
                self._send_json(503, {"ok": False, "error": "Harness server offline (start `rua serve`)"})
                return
            if path == "/api/stop":
                try:
                    bridge.tasks.kill()   # first the agent, so it sends nothing more; then the arms
                    res = ep.stop()
                    self._send_json(200, {"ok": True, "summary": str(res)})
                except Exception as e:
                    self._send_json(500, {"ok": False, "error": str(e)})
                return
            if path == "/api/lidar":   # {"sound": true | false} sets the alarm sounds; {} only reads
                try:
                    self._send_json(200, ep.call("lidar", body.get("sound") if isinstance(body.get("sound"), bool) else None))
                except Exception as e:
                    self._send_json(200, {"ok": False, "error": str(e)})
                return
            if path.startswith("/api/tools/"):
                tool = urllib.parse.unquote(path[len("/api/tools/"):])
                try:
                    self._send_json(200, {"ok": True, "summary": manual_tool(ep, tool, body.get("args") or {})})
                except Exception as e:   # a refusal of the harness is the answer the operator needs
                    self._send_json(200, {"ok": False, "error": str(e).removeprefix("HarnessError: ")})
                return
            if path == "/api/chat/interrupt":
                self._send_json(200, {"ok": True, "stopped": bridge.tasks.kill()})
                return
            if path == "/api/chat":
                text = str(body.get("text") or "").strip()
                if not text or body.get("confirmed") is not True:   # the page asks the operator first (live.ts): a sentence moves real arms
                    self._send_json(400, {"ok": False, "error": "a task needs text and the operator's confirmation"})
                    return
                turn = f"t{int(time.time() * 1000)}"
                try:
                    bridge.tasks.start(text, turn)
                    self._send_json(200, {"ok": True, "turn_id": turn})
                except RuntimeError as e:
                    self._send_json(409, {"ok": False, "error": str(e)})
                return
            self._send_json(404, {"ok": False, "error": "Unknown endpoint"})

        def _serve_file(self, file_path: Path):
            data = file_path.read_bytes()
            ctype, _ = mimetypes.guess_type(str(file_path))
            if file_path.suffix == ".stl":
                ctype = "model/stl"
            self.send_response(200)
            self.send_header("Content-Type", ctype or "application/octet-stream")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _serve_mjpeg(self, cam_name: str):
            boundary = b"frame"
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while not bridge.stop_event.is_set():
                    with bridge.lock:
                        v = bridge.latest_v
                    cam = (v or {}).get("cams", {}).get(cam_name)
                    if cam and cam.get("jpeg"):
                        jpg = cam["jpeg"]
                        self.wfile.write(b"--" + boundary + b"\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        self.wfile.flush()
                    time.sleep(0.12)
            except (BrokenPipeError, ConnectionResetError, OSError):
                return

        def _handle_ws(self):
            key = self.headers.get("Sec-WebSocket-Key", "")
            accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
            self.send_response(101, "Switching Protocols")
            self.send_header("Upgrade", "websocket")
            self.send_header("Connection", "Upgrade")
            self.send_header("Sec-WebSocket-Accept", accept)
            self.end_headers()

            sock = self.connection
            with bridge.lock:
                v = bridge.latest_v
                jmeta = bridge.joint_meta
                bridge.clients.add(sock)
            try:
                if v is not None:
                    bridge_send(sock, ws_encode_text(json.dumps(view_state_to_hello(v, jmeta))))
                    bridge_send(sock, ws_encode_text(json.dumps(view_state_to_state(v, jmeta))))
                if bridge.last_markers_msg is not None:   # sent only on a change: a page opened later would show no objects
                    bridge_send(sock, bridge.last_markers_msg)
                while not bridge.stop_event.is_set():
                    data = sock.recv(1024)
                    if not data:
                        break
            except OSError:
                pass
            finally:
                with bridge.lock:
                    bridge.clients.discard(sock)

    return Handler


def run(host: str = "127.0.0.1", port: int = 8765, hz: float = 10.0, perceive: bool = False, mode: str = "real"):
    global MODE
    MODE = mode
    repo_root = find_repo_root()
    bridge = _BridgeState(repo_root, hz=hz, perceive=perceive)
    t = threading.Thread(target=bridge.poll_loop, daemon=True)
    t.start()
    server = ThreadingHTTPServer((host, port), _make_handler(bridge))
    print(f"rua web UI on http://{host}:{port}  (waiting for `rua serve`)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop_event.set()
        server.server_close()
