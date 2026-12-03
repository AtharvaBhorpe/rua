"""Local RPC between the agent's kernel and the harness server (multiprocessing.connection,
authenticated with a per-user key). Requests are (name, args, kwargs); replies are
(True, value) or (False, message). Only names in harness.API are served."""

import os
import secrets
import threading
import time
import traceback
from multiprocessing.connection import Client, Listener
from pathlib import Path

SERVER_ADDR = ("127.0.0.1", int(os.environ.get("RUA_SERVER_PORT", "6021")))  # RUA_PORT is the arm's serial port (pixi tasks)
KERNEL_ADDR = ("127.0.0.1", int(os.environ.get("RUA_KERNEL_PORT", "6022")))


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


def serve(harness, api, address=SERVER_ADDR):
    """Serve harness methods in `api`. Motions are serialised by a lock; `stop` and `observe`
    never wait for it, so the agent (or you) can always stop a running motion."""
    from .harness import HarnessError

    lock = threading.Lock()
    nolock = {"stop", "observe", "objects", "preview", "camera", "annotate"}
    listener = Listener(address, authkey=authkey())

    def handle(conn):
        try:
            while True:
                try:
                    name, args, kwargs = conn.recv()
                except (EOFError, OSError):
                    return
                if name not in api:
                    conn.send((False, f"HarnessError: '{name}' is not part of the API: {api}"))
                    continue
                try:
                    if name == "view_state":  # the viewer's poll never waits for a motion, and looks again only while nothing else runs
                        idle = lock.acquire(blocking=False)
                        try:
                            val = harness.view_state(*args, **{**kwargs, "perceive": bool(kwargs.get("perceive")) and idle})
                        finally:
                            if idle:
                                lock.release()
                    elif name in nolock:
                        val = getattr(harness, name)(*args, **kwargs)
                    else:
                        with lock:
                            val = getattr(harness, name)(*args, **kwargs)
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


class Remote:
    """Client-side proxy: remote.plan_pose(...) calls Harness.plan_pose on the server."""

    def __init__(self, address=SERVER_ADDR, retries=1):
        last = None
        for _ in range(retries):
            try:
                self._c = Client(address, authkey=authkey())
                break
            except ConnectionRefusedError as e:
                last = e
                time.sleep(1)
        else:
            raise ConnectionRefusedError(f"no harness server on {address[0]}:{address[1]}. Start it with `rua serve`.") from last
        self._lock = threading.Lock()

    def call(self, name, *args, **kwargs):
        with self._lock:
            self._c.send((name, args, kwargs))
            ok, val = self._c.recv()
        if ok:
            return val
        from .sdk import HarnessError
        raise HarnessError(val)

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        return lambda *a, **k: self.call(name, *a, **k)
