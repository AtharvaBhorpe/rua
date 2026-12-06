"""An MCP server (stdio) for the cell: `rua mcp`. Each tool is one call or skill of the SDK on the running harness
(`rua serve --cell ...`), so the harness checks every motion as it does for `./rua py`: collisions, the workspace box,
the speed caps and the lidar. Registered for Claude Code in the repo's .mcp.json.

Plain JSON-RPC over stdin/stdout, one message a line (the MCP stdio transport), with the `initialize` handshake. A
newer client probes with `server/discover` first, gets "method not found" and falls back to `initialize`, as the
2026-07-28 spec asks. ponytail: stdlib only, no `mcp` package; tools only, no resources or prompts.
Each tool call runs on its own thread, so `stop` is answered while a long move is still running."""
import base64
import io
import json
import sys
import threading
from concurrent.futures import ThreadPoolExecutor

from . import rpc, sdk

VERSIONS = ("2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05")
ARM = {"type": "string", "description": "orange, black or so101. The black arm's calibration is 12 mm off: prefer the other two."}
SPEED = {"type": "number", "description": "fraction of the arm's top speed, at most 0.2 on the real cell", "default": 0.2}
TOOLS = {
    "cell_state": (("The arms (tool position, gripper % open, held object), the objects the cameras see (id, label, "
                    "centre and size in m, cell frame: the board's centre, z up) and the lidar zone. look=true looks again first."),
                   {"look": {"type": "boolean", "default": False}}, []),
    "picture": ("A camera picture with the scene model drawn on it: boxes on the objects, the jaws now.",
                {"arm": ARM, "camera": {"type": "string", "description": "scene or overhead", "default": "overhead"}}, ["arm"]),
    "move": (("Plan and run a motion of one arm. `to`: a named pose (ready, home, rest), a position [x, y, z] in m with "
              "the tool pointing down, or joint angles {joint: deg}. straight=true: a straight line (for the last cm). "
              "look=false skips the camera looks before and after (1.5-3 s): only for moves that grasp nothing."),
             {"arm": ARM, "to": {"description": "named pose, [x, y, z] or {joint: deg}"}, "speed": SPEED,
              "straight": {"type": "boolean", "default": False}, "look": {"type": "boolean", "default": True}}, ["arm", "to"]),
    "gripper": ("Open or close the jaws: 'open', 'close' or percent open. `stalled` means something is between them.",
                {"arm": ARM, "position": {"description": "'open', 'close' or 0-100"}}, ["arm", "position"]),
    "pick": ("Pick an object by its id (from cell_state) and check it is held; tries twice.",
             {"arm": ARM, "object": {"type": "string"}, "speed": SPEED}, ["arm", "object"]),
    "place": ("Put the held object down at [x, y, z] (z of the table: 0) and check where it ended up.",
              {"arm": ARM, "pos": {"type": "array", "items": {"type": "number"}}, "speed": SPEED}, ["arm", "pos"]),
    "stop": ("Stop every arm now.", {}, []),
    "lidar": ("The lidar's reading: zone (FAR 60 cm slows to 65 %, NEAR 48 cm to 35 %, CRITICAL 30 cm stops), distance.", {}, []),
}


class Tools:
    def __init__(self):
        self._cell, self._lock = None, threading.Lock()

    def cell(self):
        with self._lock:   # the harness may start after this server: connect at the first call
            if self._cell is None:
                r = rpc.Remote(retries=1)
                self._cell = sdk.Cell(r, list(r.call("describe")))
            return self._cell

    def call(self, name, a):
        c = self.cell()
        if name == "stop":
            return c.stop()
        if name == "lidar":
            return c.lidar()
        if name == "cell_state":
            if a.get("look"):
                getattr(c, c.arm_names[0]).reperceive()
            arms = {}
            for n in c.arm_names:
                ob = getattr(c, n).observe()
                arms[n] = {"tcp": ob["tcp"]["pos"], "gripper_pct": ob["gripper"], "held": ob["held"]}
            objs = [{"id": o["id"], "label": o["label"], "center": [round(x, 3) for x in o["obb"]["center"]],
                     "size": [round(x, 3) for x in o["obb"]["size"]], "state": o["state"]} for o in c.objects()]
            s = c.lidar()
            return {"arms": arms, "objects": objs, "lidar": {"zone": s.get("band"), "distance_m": s.get("distance_m")}}
        ep = getattr(c, a["arm"])
        sp = a.get("speed", 0.2)
        if name == "picture":
            return {"__image__": ep.annotate(a.get("camera", "overhead"))}
        if name == "gripper":
            return ep.gripper(a["position"])
        if name == "pick":
            return ep.pick_verified(a["object"], speed=sp)
        if name == "place":
            r = ep.place_verified(a["pos"], speed=sp)
            r.pop("object", None)
            return r
        if name == "move":
            to = a["to"]
            if isinstance(to, str):
                p = ep.plan_named(to, speed=sp)
            elif isinstance(to, dict):
                p = ep.plan_joints(to, speed=sp)
            else:
                p = (ep.plan_line if a.get("straight") else ep.plan_pose)(list(to), speed=sp)
            if not p.get("ok", True):
                return {"refused": p["issues"]}
            return {"plan_s": p["duration"], **ep.execute(p, look=a.get("look", True))}
        raise KeyError(name)


def _image(path):
    """A camera picture as MCP image content, JPEG at most 1280 wide (a full PNG is several MB)."""
    from PIL import Image
    im = Image.open(path).convert("RGB")
    im.thumbnail((1280, 1280))
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=80)
    return {"type": "image", "data": base64.b64encode(buf.getvalue()).decode(), "mimeType": "image/jpeg"}


def main():
    out, write_lock = sys.stdout, threading.Lock()
    sys.stdout = sys.stderr   # stdout carries only the protocol: a stray print elsewhere would break it
    tools, pool = Tools(), ThreadPoolExecutor(max_workers=4)

    def send(msg):
        with write_lock:
            out.write(json.dumps(msg) + "\n")
            out.flush()

    def run(mid, name, args):
        try:
            res = tools.call(name, args)
            content = [_image(res["__image__"])] if isinstance(res, dict) and "__image__" in res else [{"type": "text", "text": json.dumps(res, default=str)}]
            send({"jsonrpc": "2.0", "id": mid, "result": {"content": content, "isError": False}})
        except KeyError as e:
            send({"jsonrpc": "2.0", "id": mid, "result": {"content": [{"type": "text", "text": f"missing or unknown: {e}"}], "isError": True}})
        except Exception as e:   # noqa: BLE001 - a refusal of the harness is the answer the model needs to correct itself
            if isinstance(e, (ConnectionError, EOFError, OSError)):
                tools._cell = None   # the harness restarted: connect again at the next call
            send({"jsonrpc": "2.0", "id": mid, "result": {"content": [{"type": "text", "text": str(e).removeprefix("HarnessError: ")}], "isError": True}})

    for line in sys.stdin:
        try:
            m = json.loads(line)
        except ValueError:
            continue
        mid, method, params = m.get("id"), m.get("method"), m.get("params") or {}
        if mid is None:   # a notification (initialized, cancelled): nothing to answer
            continue
        if method == "initialize":
            v = params.get("protocolVersion")
            send({"jsonrpc": "2.0", "id": mid, "result": {"protocolVersion": v if v in VERSIONS else VERSIONS[0],
                  "capabilities": {"tools": {}}, "serverInfo": {"name": "rua", "version": "1"}}})
        elif method == "ping":
            send({"jsonrpc": "2.0", "id": mid, "result": {}})
        elif method == "tools/list":
            send({"jsonrpc": "2.0", "id": mid, "result": {"tools": [
                {"name": n, "description": d, "inputSchema": {"type": "object", "properties": p, "required": req}}
                for n, (d, p, req) in TOOLS.items()]}})
        elif method == "tools/call":
            if params.get("name") not in TOOLS:
                send({"jsonrpc": "2.0", "id": mid, "error": {"code": -32602, "message": f"unknown tool {params.get('name')}"}})
            else:
                pool.submit(run, mid, params["name"], params.get("arguments") or {})
        else:
            send({"jsonrpc": "2.0", "id": mid, "error": {"code": -32601, "message": f"method not found: {method}"}})


if __name__ == "__main__":
    main()
