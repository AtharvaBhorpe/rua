"""The gate: teammates drive the cell over the wifi, one at a time, each for a limited turn.

    rua gate [--port 6030] [--limit 300]      # on the cell's machine, next to `rua serve`

It listens on the LAN and forwards each teammate's calls to the harness server, which stays on 127.0.0.1. Who may come
in: ~/.rua/remote/users.yaml, {name: {token: <secret>, role: member|admin}}. A teammate's own `rua kernel`, `rua py`,
`rua stop`, `rua status` and the SDK reach it with RUA_HOST=<ip>:<port> and RUA_TOKEN=<name>:<token> (rpc.Remote).

One lease at a time (`rua remote take`), `--limit` seconds long (default 5 min); after a turn the same member waits one
limit before taking it again, so the others get theirs. Without the lease only stop, observe and describe pass. When a
lease ends (run out, released, revoked) the gate stops the arm's motion. Admins: `rua remote extend <+/-s>` (the
current lease), `rua remote limit <s>` (the next leases), `rua remote revoke`; they also skip the wait between turns.
The operator's own kernel and agent on this machine talk to the server directly and are not gated.
"""

import io
import os
import pickle
import secrets
import threading
import time
from multiprocessing.connection import Listener, answer_challenge, deliver_challenge
from pathlib import Path

import yaml

from . import rpc
from .rpc import CALLS, CELL_CALLS, HarnessError

NO_LEASE = {"stop", "observe", "describe"}                    # anyone signed in: stopping must never wait for a turn
ADMIN_ONLY = {"calibrate_scene", "calibrate_depth", "calibrate_wrist", "relocalize_camera", "sim_truth"}   # write the operator's calibration / scoring
FILE_CALLS = {"preview", "annotate", "view"}                  # return a PNG path on this machine: the gate sends the picture itself


def users_file():
    return Path(os.environ.get("RUA_WORKDIR", Path.home() / ".rua")) / "remote" / "users.yaml"


class Leases:
    """Who holds the cell and until when. Not thread-safe: the gate holds its lock around every call."""

    def __init__(self, limit_s=300.0, clock=time.monotonic):
        self.limit, self.clock = float(limit_s), clock
        self.holder, self.until, self.rest = None, 0.0, {}   # rest: name -> when that member may take it again

    def status(self):
        left = max(0.0, self.until - self.clock()) if self.holder else 0.0
        return {"holder": self.holder, "left_s": round(left), "limit_s": round(self.limit)}

    def end(self):
        """End the current lease; returns who held it (None if nobody)."""
        h, self.holder = self.holder, None
        if h:
            self.rest[h] = self.clock() + self.limit
        return h

    def expired(self):
        """The holder whose lease has just run out (and ends it), else None."""
        return self.end() if self.holder and self.clock() >= self.until else None

    def take(self, who, admin=False):
        if self.holder == who:
            return self.status()
        if self.holder:
            raise HarnessError(f"busy: held by {self.holder}, {self.status()['left_s']} s left")
        wait = self.rest.get(who, 0) - self.clock()
        if wait > 0 and not admin:
            raise HarnessError(f"your turn ended: take it again in {wait:.0f} s, or ask an admin")
        self.holder, self.until = who, self.clock() + self.limit
        return self.status()

    def check(self, who):
        if self.holder != who:
            busy = f"held by {self.holder}, {self.status()['left_s']} s left" if self.holder else "free"
            raise HarnessError(f"you do not hold the cell ({busy}): `rua remote take` first")

    def extend(self, s):
        if not self.holder:
            raise HarnessError("nobody holds the cell")
        self.until += float(s)
        return self.status()


class _Calls(pickle.Unpickler):
    """Requests come from the network: plain data and numpy arrays only, never an arbitrary class (pickle runs code)."""
    OK = {("numpy", "ndarray"), ("numpy", "dtype"), ("numpy.core.multiarray", "_reconstruct"), ("numpy._core.multiarray", "_reconstruct"),
          ("numpy.core.multiarray", "scalar"), ("numpy._core.multiarray", "scalar")}

    def find_class(self, module, name):
        if (module, name) in self.OK:
            return super().find_class(module, name)
        raise pickle.UnpicklingError(f"{module}.{name} cannot cross the gate")


class Gate:
    def __init__(self, users, limit_s=300.0, upstream=rpc.SERVER_ADDR):
        self.users, self.upstream = users, upstream
        self.leases, self.lock = Leases(limit_s), threading.Lock()

    def _stop(self, why):
        try:
            rpc.Remote(self.upstream).stop()   # its own connection: never waits behind the holder's running call
            print(f"gate: {why}; arm stopped", flush=True)
        except Exception as e:
            print(f"gate: {why}; COULD NOT STOP THE ARM: {e}", flush=True)

    def watch(self):
        while True:
            time.sleep(0.25)
            with self.lock:
                h = self.leases.expired()
            if h:
                self._stop(f"{h}'s lease ran out")

    def admin(self, who, op, args):
        """The gate's own calls: gate.status|take|release for everyone, gate.extend|limit|revoke for admins."""
        is_admin = self.users[who].get("role") == "admin"
        if op in ("extend", "limit", "revoke") and not is_admin:
            raise HarnessError(f"gate.{op} is for admins")
        ended = None
        with self.lock:
            L = self.leases
            if op == "status":
                out = L.status()
            elif op == "take":
                out = L.take(who, is_admin)
            elif op == "release":
                ended = L.end() if L.holder == who else None
                out = L.status()
            elif op == "extend":
                out = L.extend(args[0])
            elif op == "limit":
                L.limit = float(args[0])
                out = L.status()
            elif op == "revoke":
                ended = L.end()
                out = L.status()
            else:
                raise HarnessError(f"gate.{op}: the gate's calls are status, take, release, extend, limit, revoke")
            print(f"gate: {who} {op} {list(args)} -> {out}", flush=True)
        if ended:
            self._stop(f"{ended}'s lease ended ({op} by {who})")
        return out

    def forward(self, who, up, name, args, kwargs):
        method = name.rpartition(".")[2]
        if CALLS.get(method, CELL_CALLS.get(method, "")).split()[:1] != ["agent"]:
            raise HarnessError(f"'{name}' is not served over the gate")
        if method in ADMIN_ONLY and self.users[who].get("role") != "admin":
            raise HarnessError(f"'{method}' changes the operator's calibration: an admin only")
        if "path" in kwargs:
            raise HarnessError("path= writes a file on the cell's machine: leave it out, the picture comes back to you")
        if method not in NO_LEASE:
            with self.lock:
                self.leases.check(who)
        val = up.call(name, *args, **kwargs)
        if method in FILE_CALLS and isinstance(val, str) and Path(val).is_file():
            return ("__file__", Path(val).name, Path(val).read_bytes())
        return val

    def handle(self, conn):
        try:
            who = conn.recv_bytes(64).decode(errors="replace")   # before the handshake: raw bytes, never unpickled
            key = self.users.get(who, {}).get("token") or secrets.token_hex(16)   # an unknown name fails like a wrong token
            deliver_challenge(conn, str(key).encode())
            answer_challenge(conn, str(key).encode())
        except Exception:
            conn.close()
            return
        print(f"gate: {who} connected", flush=True)
        up = None
        try:
            while True:
                try:
                    name, args, kwargs = _Calls(io.BytesIO(conn.recv_bytes(1 << 24))).load()
                except (EOFError, OSError):
                    return
                except Exception as e:
                    conn.send((False, f"HarnessError: bad request: {e}"))
                    continue
                try:
                    if name.startswith("gate."):
                        val = self.admin(who, name[5:], args)
                    else:
                        up = up or rpc.Remote(self.upstream)   # one server connection per teammate, as a local kernel has
                        val = self.forward(who, up, name, args, kwargs)
                    conn.send((True, val))
                except HarnessError as e:
                    msg = str(e)
                    conn.send((False, msg if msg.startswith("HarnessError") else f"HarnessError: {msg}"))
                except Exception as e:
                    conn.send((False, f"InternalError in {name}: {type(e).__name__}: {e}"))
        finally:
            print(f"gate: {who} left", flush=True)
            conn.close()

    def serve(self, address):
        # ponytail: plain TCP on the LAN. Tokens never cross the wire (HMAC challenge both ways), but the traffic is not
        # encrypted or protected after the handshake: fine on the team's wifi; put TLS or an ssh tunnel in front before it leaves the LAN.
        # A member holding the lease can move the arm anywhere the harness allows: give tokens only to people you would hand the arm to.
        listener = Listener(address, backlog=16)   # no authkey: handle() runs the challenge with the key of the name it is given
        threading.Thread(target=self.watch, daemon=True).start()

        def loop():
            while True:
                try:
                    c = listener.accept()
                except OSError:
                    return
                threading.Thread(target=self.handle, args=(c,), daemon=True).start()

        threading.Thread(target=loop, daemon=True).start()
        return listener


def load_users(path=None):
    f = Path(path) if path else users_file()
    if not f.exists():
        f.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(f, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "w") as fh:
            fh.write(f"# Who may drive the cell through `rua gate`. Give each teammate their name and token: RUA_TOKEN=<name>:<token>\n"
                     f"operator: {{token: {secrets.token_hex(16)}, role: admin}}\n"
                     f"# alice: {{token: {secrets.token_hex(16)}, role: member}}\n")
        print(f"gate: wrote {f}: add your teammates there", flush=True)
    users = yaml.safe_load(f.read_text()) or {}
    for n, u in users.items():
        if not str(u.get("token", "")) or len(str(u["token"])) < 16:
            raise SystemExit(f"{f}: {n} needs a token of 16 characters or more")
    return users
