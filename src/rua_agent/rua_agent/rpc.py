"""Local RPC between the agent's kernel and the harness server (multiprocessing.connection,
authenticated with a per-user key). Requests are (name, args, kwargs); replies are
(True, value) or (False, message). Only names in CALLS are served."""

import contextlib
import os
import secrets
import threading
import time
import traceback
from multiprocessing.connection import Client, Listener, answer_challenge, deliver_challenge
from pathlib import Path

SERVER_ADDR = ("127.0.0.1", int(os.environ.get("RUA_SERVER_PORT", "6021")))  # RUA_PORT is the arm's serial port (pixi tasks)
KERNEL_ADDR = ("127.0.0.1", int(os.environ.get("RUA_KERNEL_PORT", "6022")))

# Every Harness method that crosses the wire, declared once: serve() answers these, the agent's
# client (sdk.py) offers the "agent" ones as ep.<name>, test_calls.py checks each is one method.
# "<who> <wait>": who is agent (ep.<name>) or server (the viewer only); wait is lock (waits for a
# running motion), free (never waits, so a motion can always be stopped) or idle (never waits, and
# its perceive=True holds only while nothing else runs).
CALLS = {
    "observe": "agent free", "objects": "agent free", "lidar": "agent free", "reperceive": "agent lock", "segment": "agent lock",
    "define_object": "agent lock", "forget_object": "agent lock", "grasps": "agent lock",
    "rgb": "agent lock", "depth": "agent lock", "height_map": "agent lock", "camera": "agent free",
    "view": "agent lock", "annotate": "agent free",
    "allow_touch": "agent lock", "allow_contact": "agent lock", "look_for": "agent lock", "attach": "agent lock", "detach": "agent lock", "ik": "agent lock",
    "plan_pose": "agent lock", "plan_joints": "agent lock", "plan_named": "agent lock", "plan_line": "agent lock",
    "plan_swivel": "agent lock", "preview": "agent free", "execute": "agent lock", "gripper": "agent lock", "stop": "agent free",
    "sim_setup": "agent lock", "sim_truth": "agent lock",
    "calibrate_scene": "agent lock", "calibrate_depth": "agent lock", "calibrate_wrist": "agent lock",
    "relocalize_camera": "agent lock", "check_calibration": "agent lock",
    "view_state": "server idle",
}


# What the cell itself answers (cell.py). In a cell an arm's call carries its arm: "orange.plan_pose" is CALLS["plan_pose"] on the orange.
CELL_CALLS = {"describe": "agent free", "objects": "agent free", "lidar": "agent free", "who_reaches": "agent lock", "handover": "agent lock", "reach_map": "agent lock", "stop": "agent free",
              "plan_together": "agent lock", "execute": "agent lock", "view_state": "server idle"}


LOCK = threading.RLock()   # serve()'s: one call computes at a time (the scene, the planners and the arms' state are shared)


@contextlib.contextmanager
def unlocked():
    """While an arm waits on its controller or gripper, the server serves the other calls (the other arms plan and run
    around the path this one has reserved). Nothing to give back when this thread does not hold the lock (tests, nested)."""
    try:
        LOCK.release()
    except RuntimeError:
        yield
        return
    try:
        yield
    finally:
        LOCK.acquire()


class HarnessError(Exception):
    """A refusal the agent should react to: its message says what to fix."""


def authkey() -> bytes:
    """Random key in ~/.config/rua/authkey (mode 600). The sockets carry pickles, so a known key
    would let any local program drive the arm."""
    if os.environ.get("RUA_AUTHKEY"):
        return os.environ["RUA_AUTHKEY"].encode()
    f = Path.home() / ".config" / "rua" / "authkey"
    if not f.exists():
        f.parent.mkdir(parents=True, exist_ok=True)
        try:
            fd = os.open(f, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            with os.fdopen(fd, "w") as fh:
                fh.write(secrets.token_hex(16))
        except FileExistsError:
            time.sleep(0.2)
    return f.read_text().strip().encode()


def resolve(target, name):
    """(the bound method, how it waits) for a call's name. `target`: one arm's Harness, or a Cell with `.arms`."""
    arm, _, method = name.rpartition(".")
    arms = getattr(target, "arms", None)
    if arms is None:
        table, obj = CALLS, target
        if arm:
            raise HarnessError(f"'{name}': this server drives one arm; its calls carry no arm name")
    elif arm:
        table, obj = CALLS, arms.get(arm)
        if obj is None:
            raise HarnessError(f"'{name}': no arm '{arm}'. Arms: {sorted(arms)}")
    else:
        table, obj = CELL_CALLS, target
    if method not in table:
        hint = f" (an arm's call needs its arm: {sorted(arms)[0]}.{method})" if arms is not None and not arm and method in CALLS else ""
        raise HarnessError(f"'{name}' is not part of the API{hint}: {list(table)}")
    return getattr(obj, method), table[method].split()[1]


def serve(harness, address=SERVER_ADDR):
    """Serve the harness methods in CALLS. Calls are serialised by a lock, given back while an arm waits on its motion
    (unlocked), so the arms of a cell move at once; the "free" calls (`stop`, `observe`, ...) never wait for it, so the
    agent (or you) can always stop a running motion."""
    lock = LOCK
    listener = Listener(address, authkey=authkey())

    def handle(conn):
        try:
            while True:
                try:
                    name, args, kwargs = conn.recv()
                except (EOFError, OSError):
                    return
                try:
                    call, wait = resolve(harness, name)
                except HarnessError as e:
                    conn.send((False, f"HarnessError: {e}"))
                    continue
                try:
                    if wait == "idle":  # the viewer's poll never waits for a motion, and looks again only while nothing else runs
                        idle = lock.acquire(blocking=False)
                        try:
                            val = call(*args, **{**kwargs, "perceive": bool(kwargs.get("perceive")) and idle})
                        finally:
                            if idle:
                                lock.release()
                    elif wait == "free":
                        val = call(*args, **kwargs)
                    else:
                        with lock:
                            val = call(*args, **kwargs)
                    conn.send((True, val))
                except HarnessError as e:
                    conn.send((False, f"HarnessError: {e}"))
                except TypeError as e:
                    conn.send((False, f"HarnessError: {name}: {e}"))
                except Exception as e:
                    conn.send((False, f"InternalError in {name}: {type(e).__name__}: {e}\n{traceback.format_exc(limit=4)}"))
        finally:
            conn.close()

    def loop():
        while True:
            try:
                c = listener.accept()
            except OSError:
                return
            except Exception:
                continue  # a client with the wrong key
            threading.Thread(target=handle, args=(c,), daemon=True).start()

    t = threading.Thread(target=loop, daemon=True)
    t.start()
    return listener, t


def _gate_client(address):
    """Sign in to `rua gate` (gate.py): the name in the clear, then the token proved both ways without sending it."""
    user, _, token = os.environ.get("RUA_TOKEN", "").partition(":")
    if not token:
        raise HarnessError("RUA_HOST is set: also set RUA_TOKEN=<name>:<token> (ask the cell's operator)")
    c = Client(address)
    c.send_bytes(user.encode())
    try:
        answer_challenge(c, token.encode())
        deliver_challenge(c, token.encode())
    except Exception as e:
        raise HarnessError(f"the gate at {address[0]}:{address[1]} refused {user}: wrong name or token ({type(e).__name__})") from e
    return c


class Remote:
    """Client-side proxy: remote.plan_pose(...) calls Harness.plan_pose on the server."""

    def __init__(self, address=None, retries=1):
        """`address` None: the gate at RUA_HOST=<ip>:<port> when set (a teammate's machine, RUA_TOKEN=<name>:<token>), else this machine's server."""
        gate = address is None and os.environ.get("RUA_HOST")
        if gate:
            host, _, port = gate.rpartition(":")
            address = (host, int(port))
        address = address or SERVER_ADDR
        self._open = lambda: _gate_client(address) if gate else Client(address, authkey=authkey())  # noqa: E731
        self._local = threading.local()   # a connection per thread: one arm's motion does not hold up another thread's calls
        last = None
        for _ in range(retries):
            try:
                self._local.c = self._open()
                break
            except ConnectionRefusedError as e:
                last = e
                time.sleep(1)
        else:
            raise ConnectionRefusedError(f"no harness server on {address[0]}:{address[1]}. Start it with `rua serve`.") from last

    def call(self, name, *args, **kwargs):
        c = getattr(self._local, "c", None) or self._open()
        self._local.c = c
        c.send((name, args, kwargs))
        ok, val = c.recv()
        if ok:
            if isinstance(val, tuple) and len(val) == 3 and val[0] == "__file__":   # a picture from the gate: kept here, its path returned
                f = Path(os.environ.get("RUA_WORKDIR", Path.home() / ".rua")) / "images" / Path(val[1]).name
                f.parent.mkdir(parents=True, exist_ok=True)
                f.write_bytes(val[2])
                return str(f)
            return val
        raise HarnessError(val)

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        return lambda *a, **k: self.call(name, *a, **k)
