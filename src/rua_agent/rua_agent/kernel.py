"""The agent's persistent Python kernel: a child process that keeps its variables between cells,
with `ep` (the robot and its scene), `rh` (helpers), `np` and `show` preloaded. The agent runs cells with `rua py '<code>'`.

The kernel is started with ROS discovery switched off and a different ROS domain, so even if the
agent's code imports rclpy it cannot find the controllers: the harness server is its only door to
the robot. (This is a guard against mistakes, not a security boundary against hostile code.)
"""

import json
import os
import selectors
import signal
import subprocess
import sys
import time
from pathlib import Path

CHILD = r'''
import io, json, os, sys, traceback, contextlib, signal, time
from pathlib import Path
out = os.fdopen(os.dup(1), "w")
os.dup2(2, 1)
sys.stdout = sys.__stdout__ = os.fdopen(1, "w", buffering=1)
import numpy as np
from rua_agent import sdk as rh
WORK = Path.cwd()
(WORK / "images").mkdir(exist_ok=True)
_shown = []

def show(x, caption=None):
    """Attach an image (a path, e.g. from rh.preview, or an array) to this cell's result."""
    p = str(x)
    _shown.append({"path": p, "caption": caption})
    print(f"[shown {p}{': ' + caption if caption else ''}]")
    return p

ep = rh.Episode()
G = {"rh": rh, "ep": ep, "np": np, "show": show, "__name__": "__main__"}
try:
    ep.connect(retries=int(os.environ.get("RUA_CONNECT_RETRIES", "60")))
    try:   # a cell's server (rua serve --cell): `cell`, with cell.orange, cell.black, cell.so101 in place of the one `ep`
        G["cell"] = rh.Cell(ep._r, list(ep._r.call("describe")))
        del G["ep"]
    except rh.HarnessError:
        pass   # one arm: `ep`
except Exception as e:
    print(f"could not reach the harness server yet: {e}", file=sys.stderr)
signal.signal(signal.SIGINT, signal.default_int_handler)
for line in sys.stdin:
    msg = json.loads(line)
    _shown.clear()
    buf_o, buf_e = io.StringIO(), io.StringIO()
    err = None
    try:
        with contextlib.redirect_stdout(buf_o), contextlib.redirect_stderr(buf_e):
            code = compile(msg["code"], "<cell>", "exec")
            exec(code, G)
    except KeyboardInterrupt:
        err = "KeyboardInterrupt: the cell ran past its timeout and was interrupted"
    except BaseException:
        err = traceback.format_exc(limit=6)
    out.write(json.dumps({"stdout": buf_o.getvalue(), "stderr": buf_e.getvalue(), "error": err, "images": list(_shown)}) + "\n")
    out.flush()
'''


def isolated_env():
    env = dict(os.environ)
    for k in ("ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS"):
        env.pop(k, None)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "OFF"
    env["ROS_DOMAIN_ID"] = str((int(os.environ.get("ROS_DOMAIN_ID", "0")) + 101) % 232)
    env["PYTHONUNBUFFERED"] = "1"
    return env


class Kernel:
    def __init__(self, workdir: Path):
        self.workdir = Path(workdir)
        self.workdir.mkdir(parents=True, exist_ok=True)
        self._start()

    def _start(self):
        self.log = open(self.workdir / "kernel.log", "a")
        self.p = subprocess.Popen([sys.executable, "-c", CHILD], cwd=self.workdir, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=self.log, text=True, env=isolated_env())

    def _tail(self):
        self.log.flush()
        try:
            return (self.workdir / "kernel.log").read_text()[-3000:]
        except OSError:
            return ""

    def restart(self):
        self.close()
        self._start()

    def run(self, code: str, timeout_s: float = 300) -> dict:
        if self.p.poll() is not None:
            self._start()
        try:
            self.p.stdin.write(json.dumps({"code": code}) + "\n")
            self.p.stdin.flush()
        except (BrokenPipeError, OSError):
            self._start()
            return {"stdout": "", "stderr": "", "error": "the kernel had died and was restarted: variables are gone", "images": []}
        sel = selectors.DefaultSelector()
        sel.register(self.p.stdout, selectors.EVENT_READ)
        t0, interrupted = time.time(), False
        while True:
            if sel.select(timeout=0.5):
                line = self.p.stdout.readline()
                if not line:
                    tail = self._tail()
                    self._start()
                    return {"stdout": "", "stderr": tail, "error": "the kernel died and was restarted: variables are gone", "images": []}
                return json.loads(line)
            if not interrupted and time.time() - t0 > timeout_s:
                self.p.send_signal(signal.SIGINT)
                interrupted = True
            elif interrupted and time.time() - t0 > timeout_s + 60:
                self.restart()
                return {"stdout": "", "stderr": "", "error": f"the cell ran past {timeout_s:.0f} s and ignored the interrupt; kernel restarted", "images": []}

    def close(self):
        try:
            self.p.kill()
            self.p.wait(5)
        except Exception:
            pass
        self.log.close()
