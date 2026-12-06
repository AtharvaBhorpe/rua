"""rua: command line for the harness.

  rua serve            start the harness server (needs the arm controllers running; --world sim adds the practice world)
  rua kernel           start the agent's persistent Python kernel
  rua py '<code>'      run a cell in the kernel and print its result (what the coding agent calls)
  rua py -f cell.py    same, from a file
  rua reset            restart the kernel (variables are lost)
  rua stop             cancel the running motion (works while a cell is moving the arm)
  rua status           print observe() as JSON
  rua view             the Rerun window: the arm's twin, the cameras, depth points and the scene model (waits for `rua serve`)
  rua web              the 3D blueprint web UI (serves the React/Three.js interface against `rua serve`)
  rua gate             let teammates drive the cell over the LAN, one at a time (gate.py; next to `rua serve`)
  rua remote <op> [s]  the gate's lease, from a teammate's machine: status | take | release; admins: extend <+/-s> | limit <s> | revoke
  rua markers          write the calibration targets of a robot's config as PDFs to print (A4, true size)
"""

import argparse
import json
import os
import signal
import sys
import threading
import time
from multiprocessing.connection import Client, Listener
from pathlib import Path

from . import rpc


def _workdir():
    return Path(os.environ.get("RUA_WORKDIR", Path.home() / ".rua"))


def cmd_serve(a):
    if a.cell:   # the cell: every arm of config/cell/cell.yaml, on the cell's MoveIt stack (pixi run cell or cell-mock)
        from .cell import Cell
        h = Cell(a.cell, workdir=_workdir(), world=a.world, confirm=a.confirm)
    else:
        from .harness import Harness
        h = Harness(cfg_path=a.config, workdir=_workdir(), world=a.world, allow_truth=a.truth, confirm=a.confirm)
    listener, _ = rpc.serve(h)
    print(f"rua harness serving on {rpc.SERVER_ADDR[0]}:{rpc.SERVER_ADDR[1]}  (workdir {h.workdir})", flush=True)
    if not a.no_web:   # the web UI next to the server, on by default (web_ui.py); a second server on this machine: --no-web or RUA_WEB_PORT
        def web():
            try:
                from .web_ui import run
                run(port=int(os.environ.get("RUA_WEB_PORT", "8765")), mode="sim" if a.world == "sim" else "real")
            except OSError as e:
                print(f"rua web UI not started: {e}", flush=True)
        threading.Thread(target=web, daemon=True).start()
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        while not stop.is_set():
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    listener.close()
    h.ros.shutdown()


def cmd_kernel(a):
    from .kernel import Kernel
    k = Kernel(_workdir() / "kernel")
    listener = Listener(rpc.KERNEL_ADDR, authkey=rpc.authkey())
    print(f"rua kernel on {rpc.KERNEL_ADDR[0]}:{rpc.KERNEL_ADDR[1]}", flush=True)
    try:
        while True:
            conn = listener.accept()
            try:
                op, payload = conn.recv()
                if op == "run":
                    conn.send(k.run(payload["code"], payload.get("timeout", 300)))
                elif op == "reset":
                    k.restart()
                    conn.send({"stdout": "kernel restarted\n", "stderr": "", "error": None, "images": []})
            except (EOFError, OSError):
                pass
            finally:
                conn.close()
    except KeyboardInterrupt:
        k.close()


def _kernel_call(op, payload):
    c = Client(rpc.KERNEL_ADDR, authkey=rpc.authkey())
    c.send((op, payload))
    return c.recv()


def _print(res):
    if res.get("stdout"):
        sys.stdout.write(res["stdout"])
    if res.get("stderr"):
        sys.stdout.write("[stderr]\n" + res["stderr"])
    for im in res.get("images", []):
        print(f"[image] {im['path']}" + (f"  {im['caption']}" if im.get("caption") else ""))
    if res.get("error"):
        print("[error]\n" + res["error"].rstrip())
        return 1
    return 0


def cmd_py(a):
    code = Path(a.file).read_text() if a.file else a.code
    if code is None:
        code = sys.stdin.read()
    return _print(_kernel_call("run", {"code": code, "timeout": a.timeout}))


def cmd_reset(a):
    return _print(_kernel_call("reset", {}))


def cmd_stop(a):
    print(rpc.Remote().stop())


def cmd_status(a):
    print(json.dumps(rpc.Remote().observe(), indent=1))


def cmd_web(a):
    from .web_ui import run
    run(host=a.host, port=a.port, hz=a.hz, perceive=a.perceive)


def cmd_gate(a):
    from .gate import Gate, load_users
    g = Gate(load_users(), a.limit)
    listener = g.serve((a.host, a.port))
    print(f"rua gate on {a.host}:{a.port} -> harness {rpc.SERVER_ADDR[0]}:{rpc.SERVER_ADDR[1]}, {a.limit:.0f} s a turn", flush=True)
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        listener.close()


def cmd_remote(a):
    try:
        print(json.dumps(rpc.Remote().call(f"gate.{a.op}", *([a.seconds] if a.seconds is not None else []))))
    except (rpc.HarnessError, ConnectionRefusedError) as e:
        print(str(e).removeprefix("HarnessError: "), file=sys.stderr)
        return 1


def cmd_view(a):
    from .view import run
    run(a.hz, not a.no_perceive)


def cmd_mcp(a):
    from .mcp_server import main
    main()


def cmd_markers(a):
    import yaml
    from PIL import Image
    from .harness import Harness
    from .perception.markers import print_sheets
    cal = yaml.safe_load(Path(Harness._resolve_cfg(a.config or os.environ.get("RUA_CONFIG") or "so101_pgripper")).read_text())["calibration"]
    Path(a.out).mkdir(parents=True, exist_ok=True)
    for name, page in print_sheets(cal).items():
        Image.fromarray(page).save(Path(a.out) / f"{name}.pdf", resolution=600)  # 600 dpi: the page comes out at its true size
        print(Path(a.out) / f"{name}.pdf")


def main(argv=None):
    p = argparse.ArgumentParser(prog="rua", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("serve"); s.add_argument("--no-web", action="store_true", help="do not start the web UI (http://127.0.0.1:8765) with the server"); s.add_argument("--robot", "--config", dest="config", help="so101_pgripper (default), elrobot, or a path to a harness yaml")
    s.add_argument("--cell", nargs="?", const="config/cell/cell.yaml", help="serve the cell (all its arms) instead of one robot: the cell's yaml, default config/cell/cell.yaml")
    s.add_argument("--world", choices=["sim", "ros", "none"], help="where pictures come from: sim = the practice world (boxes, a camera, jaws that hold)")
    s.add_argument("--truth", action="store_true", help="practice world only: serve its ground truth (for tests and scoring, not for the agent)")
    s.add_argument("--confirm", action="store_true", help="ask at this terminal before every motion (Enter = go): for the first days on a real arm")
    s.set_defaults(f=cmd_serve)
    s = sub.add_parser("kernel"); s.set_defaults(f=cmd_kernel)
    s = sub.add_parser("py"); s.add_argument("code", nargs="?"); s.add_argument("-f", "--file"); s.add_argument("--timeout", type=float, default=300); s.set_defaults(f=cmd_py)
    s = sub.add_parser("reset"); s.set_defaults(f=cmd_reset)
    s = sub.add_parser("stop"); s.set_defaults(f=cmd_stop)
    s = sub.add_parser("status"); s.set_defaults(f=cmd_status)
    s = sub.add_parser("view"); s.add_argument("--hz", type=float, default=8.0); s.add_argument("--no-perceive", action="store_true", help="do not look at the scene again twice a second while the arm is idle"); s.set_defaults(f=cmd_view)
    s = sub.add_parser("web"); s.add_argument("--host", default="127.0.0.1"); s.add_argument("--port", type=int, default=8765); s.add_argument("--hz", type=float, default=10.0); s.add_argument("--perceive", action="store_true"); s.set_defaults(f=cmd_web)
    s = sub.add_parser("gate"); s.add_argument("--host", default="0.0.0.0", help="the address to listen on, e.g. the wifi one only"); s.add_argument("--port", type=int, default=int(os.environ.get("RUA_GATE_PORT", "6030"))); s.add_argument("--limit", type=float, default=300, help="seconds a turn (admins change it live)"); s.set_defaults(f=cmd_gate)
    s = sub.add_parser("remote"); s.add_argument("op", choices=["status", "take", "release", "extend", "limit", "revoke"]); s.add_argument("seconds", nargs="?", type=float); s.set_defaults(f=cmd_remote)
    s = sub.add_parser("mcp", help="an MCP server (stdio) on the running harness: .mcp.json"); s.set_defaults(f=cmd_mcp)
    s = sub.add_parser("markers"); s.add_argument("--robot", "--config", dest="config"); s.add_argument("--out", default="markers"); s.set_defaults(f=cmd_markers)
    a = p.parse_args(argv)
    sys.exit(a.f(a) or 0)


if __name__ == "__main__":
    main()
