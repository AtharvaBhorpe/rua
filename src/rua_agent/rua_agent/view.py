# Ported from so101-amp (amp101/view.py, github.com/AtharvaBhorpe/so101-amp, Apache-2.0, Copyright 2026 Atharva Bhorpe).
"""`rua view`: one Rerun window on the harness, laid out as in so101-amp: the scene camera with the
model drawn on it, the scene model in 3D (the arm's twin from its URDF, object boxes, the newest
plan with the jaws along it, the path the tool point really took, the tags), the live depth points,
the wrist and overhead cameras, the obstacle map and the object table.

It polls the harness server (`rua serve`), so it never touches the arm or the cameras itself. The
window outlives this process and the server: when the server goes, the viewer waits for the next
one and starts the picture afresh in the same window."""

import math
import tempfile
import time
from collections import deque

import cv2
import numpy as np

GREEN, YELLOW, ORANGE, BLUE, RED, CYAN = (60, 200, 90), (240, 200, 40), (255, 140, 0), (70, 130, 255), (235, 60, 60), (0, 220, 220)
CAMS = ("scene", "overhead", "wrist", "so101_scene")   # so101_scene: in the cell, the SO-101's own scene camera (the D435f)


def jaws(T, opening: float) -> list:
    """Two finger lines at a tool pose: at the tips, `opening` apart along the closing axis, 35 mm long."""
    T = np.asarray(T)
    j, a, tip = T[:3, 0], T[:3, 2], T[:3, 3]
    return [[tip + s * j * opening / 2 - a * 0.035, tip + s * j * opening / 2] for s in (1, -1)] + [[tip - j * opening / 2, tip + j * opening / 2]]


def _rot(q) -> np.ndarray:
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_map(xy) -> np.ndarray:
    """Base-frame metres to the obstacle map: millimetres, robot's forward up, its left on the left."""
    xy = np.atleast_2d(np.asarray(xy, float))
    return np.column_stack([-xy[:, 1], -xy[:, 0]]) * 1000


def footprint(o: dict) -> np.ndarray:
    c, (l, w, _), a = o["obb"]["center"], o["obb"]["size"], math.radians(o["obb"]["yaw_deg"])
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return np.array(c[:2]) + np.array([[-l, -w], [l, -w], [l, w], [-l, w], [-l, -w]]) / 2 @ R.T


def blueprint(rrb, robot: str):
    hide = [f"- /{robot}/collision_geometries/**"] + [f"- /{c}/depth/**" for c in CAMS]
    drawn = ["+ $origin/**", "+ /objects/**", "+ /plan/**", "+ /jaws_now/**"]
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial2DView(origin="/scene/rgb", name="scene camera, with the model drawn on it", contents=drawn + ["+ /trail/**", "+ /workspace/**"]),
                rrb.Horizontal(rrb.Spatial2DView(origin="/so101_scene/rgb", name="the SO-101's scene camera (D435f), with the model drawn on it", contents=drawn + ["+ /trail/**", "+ /workspace/**"])
                               if robot == "cell" else rrb.Spatial2DView(origin="/wrist/rgb", name="wrist camera, with the model drawn on it", contents=drawn),
                               rrb.Spatial2DView(origin="/overhead/rgb", name="overhead camera, with the model drawn on it", contents=drawn + ["+ /trail/**", "+ /workspace/**"])),
            ),
            rrb.Vertical(
                rrb.Spatial3DView(origin="/", name="the scene model", contents=["+ /**", "- /map/**"] + [f"- /{c}/rgb/**" for c in CAMS] + hide),
                rrb.Horizontal(rrb.Spatial2DView(origin="/map", name="the cell from above (mm; cell x up, y left)" if robot == "cell" else "obstacle map (from above, mm; robot at the bottom, facing up)"),
                               rrb.Spatial3DView(origin="/", name="live depth points", contents=["+ /**", "- /plan/**", "- /map/**"] + [f"- /{c}/rgb/**" for c in CAMS] + hide[:1]),
                               rrb.TextDocumentView(origin="/model", name="objects in the model")),
            ),
        ),
        collapse_panels=True,
    )


def run(hz: float = 8.0, perceive: bool = True, memory: str = "2GB"):
    import rerun as rr
    import rerun.blueprint as rrb

    from .perception.markers import detect
    from .rpc import HarnessError, Remote

    cv2.setNumThreads(1)  # looking for tags twice a second needs no more
    rr.init("rua", recording_id="rua", spawn=False)  # one recording: a restart of this viewer or of the server carries on in the same window
    rr.spawn(memory_limit=memory)  # joins the window that is already open, if one is; it stays when this process ends
    robot = None
    while True:
        try:
            ep = Remote(retries=1)
            v = ep.view_state(urdf=True)
        except (ConnectionError, EOFError, OSError):
            print("waiting for the harness server (rua serve) ...", end="\r", flush=True)
            time.sleep(1)
            continue
        print(f"\nviewing {v['robot']}", flush=True)
        rr.set_time("time", timestamp=time.time())
        for path in ("objects", "plan", "trail", "tags", "map", "board", "jaws_now", "workspace", "visible", "cell_jaws", "reach", "reach_overlap", *CAMS):  # afresh: what was drawn for the last server is not true of this one
            rr.log(path, rr.Clear(recursive=True))  # (not "/": that takes the twin's meshes off their links)
        with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as f:
            f.write(v["urdf"])
        rr.log_file_from_path(f.name, static=True)
        tree = rr.urdf.UrdfTree.from_file_path(f.name)
        if robot != tree.name:  # the layout is sent once per robot, so what you rearrange in the window stays
            robot = tree.name
            rr.send_blueprint(blueprint(rrb, robot))
        # everything else is logged by entity path: tie the paths' root frame to the robot's root link
        rr.log("base", rr.Transform3D(parent_frame="tf#/", child_frame=tree.root_link().name), static=True)
        trail, last_look, tags = deque(maxlen=150), 0.0, {}  # the last stretch of the tool point's path, not the whole session
        while True:
            t0 = time.time()
            look = t0 - last_look > 0.5
            try:
                v = ep.view_state(perceive=look and perceive)
            except (ConnectionError, EOFError, OSError):
                print("the harness server has gone", flush=True)
                break
            except HarnessError as e:   # the server is up but could not answer (MoveIt restarting, a camera gone): try again, the window stays live
                print(f"the server could not answer: {str(e).splitlines()[0][:200]}", flush=True)
                time.sleep(1.0)
                continue
            rr.set_time("time", timestamp=time.time())
            for j in tree.joints():
                a = v["q"][j.mimic.joint] * j.mimic.multiplier + j.mimic.offset if j.mimic and j.mimic.joint in v["q"] else v["q"].get(j.name)
                if a is not None:
                    rr.log("joints", j.compute_transform(a, clamp=True))
            b, z = v["box"], v["table_z"]
            if v.get("arms"):  # the cell: each arm's box where it lies in the cell frame, and each arm's jaws
                rr.log("workspace", rr.LineStrips3D([a["box"] for a in v["arms"]], colors=[(120, 120, 120)], radii=0.0008, labels=[a["name"] for a in v["arms"]]))
                rr.log("cell_jaws", rr.LineStrips3D([s for a in v["arms"] for s in jaws(np.array(a["tcp"]), a["gripper"] * a["jaw_max"])], colors=[ORANGE], radii=0.0015))
            else:
                rr.log("workspace", rr.Boxes3D(centers=[[(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, z + 0.001]], half_sizes=[[(b[1] - b[0]) / 2, (b[3] - b[2]) / 2, 0.001]],
                                               colors=[(120, 120, 120)], fill_mode="majorwireframe", radii=0.0006))
            reach = v.get("reach") or {}   # each arm's reach on the table, a colour per arm; where they overlap, objects can be passed
            cols = {"orange": (255, 140, 0), "black": (150, 150, 160), "so101": (240, 200, 40)}
            if reach:
                rr.log("reach", rr.Points3D([[x, y, z + 0.002] for m in reach.values() for x, y in m], radii=0.004,
                                            colors=[cols.get(a, CYAN) for a, m in reach.items() for _ in m], labels=[f"{a} reaches" for a, m in reach.items() for _ in m], show_labels=False))
                both = [[x, y, z + 0.004] for i, (a, ma) in enumerate(reach.items()) for b, mb in list(reach.items())[i + 1:] for x, y in ma if [x, y] in mb]
                rr.log("reach_overlap", rr.Points3D(both, radii=0.008, colors=[(80, 255, 120)]) if both else rr.Clear(recursive=True))
            areas = {k: a for k, a in (v.get("areas") or {}).items() if a}  # the border of the visible area: objects are found inside it, nowhere else
            rr.log("visible", rr.LineStrips3D(list(areas.values()), colors=[(0, 200, 255)], radii=0.0015, labels=[f"seen by {k.split(chr(39))[0]}" for k in areas], show_labels=False) if areas else rr.Clear(recursive=True))   # hover a border for its camera

            # the scene model: green = from the camera, yellow = added by the agent, orange = in the jaws
            objs = v["objects"]
            col = [ORANGE if o["id"] == v["held"] else YELLOW if o["source"] == "agent" else GREEN for o in objs]
            rr.log("objects", rr.Boxes3D(centers=[o["obb"]["center"] for o in objs], half_sizes=[np.array(o["obb"]["size"]) / 2 for o in objs],
                                         rotation_axis_angles=[rr.RotationAxisAngle([0, 0, 1], radians=math.radians(o["obb"]["yaw_deg"])) for o in objs],
                                         colors=col, labels=[f"{o['id']} {o['obb']['size'][2] * 1000:.0f}mm" for o in objs], fill_mode="majorwireframe", radii=0.0012))
            if v.get("arms"):  # the cell: the table from above in the cell frame (x up, y left), every arm's base, box and tool
                grid = [to_map([[x, -0.6], [x, 0.6]]) for x in np.arange(-0.6, 0.61, 0.1)] + [to_map([[-0.6, y], [0.6, y]]) for y in np.arange(-0.6, 0.61, 0.1)]
                rr.log("map/workspace", rr.LineStrips2D([to_map(np.array(a["box"])[:, :2]) for a in v["arms"]], colors=[(150, 150, 150)], radii=1.0))
                rr.log("map/arms", rr.Points2D(to_map([a["base"] for a in v["arms"]] + [np.array(a["tcp"])[:2, 3] for a in v["arms"]]),
                                               colors=[(200, 200, 200)] * len(v["arms"]) + [ORANGE] * len(v["arms"]), radii=[12] * len(v["arms"]) + [6] * len(v["arms"]),
                                               labels=[a["name"] for a in v["arms"]] + ["tool"] * len(v["arms"])))
            else:
                grid = [to_map([[x, b[2]], [x, b[3]]]) for x in np.arange(0, b[1] + 1e-6, 0.1)] + [to_map([[0, y], [b[1], y]]) for y in np.arange(-0.3, 0.31, 0.1)]
                rr.log("map/workspace", rr.LineStrips2D([to_map([[b[0], b[2]], [b[1], b[2]], [b[1], b[3]], [b[0], b[3]], [b[0], b[2]]])], colors=[(150, 150, 150)], radii=1.0))
            rr.log("map/grid", rr.LineStrips2D(grid, colors=[(70, 70, 70)], radii=0.6))
            rr.log("map/objects", rr.LineStrips2D([to_map(footprint(o)) for o in objs], colors=col, radii=2.0,
                                                  labels=[f"{o['id']} {o['label'].split(' ·')[0]} {o['obb']['size'][2] * 1000:.0f}mm" for o in objs]))
            tcp = np.array(v["tcp"])
            if not v.get("arms"):
                rr.log("map/robot", rr.Points2D(to_map([[0, 0], tcp[:2, 3]]), colors=[(200, 200, 200), ORANGE], radii=[12, 6], labels=["base", "tool"]))
            rows = "\n".join(f"| {o['id']} | {o['label']} | {'held' if o['id'] == v['held'] else o['state']} | {'added by the agent' if o['source'] == 'agent' else 'camera'} | "
                             f"{o['obb']['center'][0]:.3f}, {o['obb']['center'][1]:.3f} | {o['note']} |" for o in objs)
            p = v["plan"]
            uncal = [n for n, c in v["cams"].items() if c["T_world_cam"] is None or c.get("nominal")]
            text = (f"**{v['robot']}**" + (f" · not calibrated: {', '.join(uncal)}" if uncal else "") + f"\n\n| id | what | state | from | x, y (m) | note |\n|---|---|---|---|---|---|\n{rows}\n\n"
                    + (f"**plan {p['id']}** ({p['kind']}): {'ok' if p['ok'] else 'REFUSED'}, {p['n']} steps" + "".join(f"\n- {m}" for m in p["issues"]) if p else "no plan waiting")
                    + f"\n\n**last motion:** {' '.join(v['last'][1:]) or '-'}" + "".join(f"\n- {n}" for n in v["notes"]))
            rr.log("model", rr.TextDocument(text, media_type="text/markdown"))

            # the newest plan: its path, and the jaws at every step drawn (hover one for its step, height and jaw turn)
            if p and p["tcp"]:
                Ts = np.array(p["tcp"])
                c = BLUE if p["ok"] else RED
                rr.log("plan/path", rr.LineStrips3D([Ts[:, :3, 3]], colors=[c], radii=0.0015))
                lab = [f"step {k}/{p['n']} z {T[2, 3] * 1000:.0f} mm, jaws turned {math.degrees(math.atan2(T[1, 0], T[0, 0])):.0f} deg" for k, T in zip(p["steps"], Ts) for _ in range(3)]
                rr.log("plan/jaws", rr.LineStrips3D([s for T in Ts for s in jaws(T, v["jaw_max"])], colors=[c], radii=0.0008, labels=lab, show_labels=False))
                rr.log("map/plan", rr.LineStrips2D([to_map(Ts[:, :2, 3])], colors=[c], radii=1.5))
                rr.log("plan/end", rr.Points3D([Ts[0, :3, 3], Ts[-1, :3, 3]], colors=[c, RED], radii=0.004, labels=["start", "end"]))
            else:
                for path in ("plan/path", "plan/jaws", "plan/end", "map/plan"):
                    rr.log(path, rr.Clear(recursive=True))
            g = v["grasp"]
            if g:  # look before you move: the jaws at hover and at the grasp, as ep.annotate draws them
                Tg = np.eye(4)
                Tg[:3, :3], Tg[:3, 3] = _rot(g["quat"]), g["pos"]
                Th = Tg.copy()
                Th[:3, 3] = g["hover"]
                rr.log("plan/hover", rr.LineStrips3D(jaws(Th, g["open"] / 100 * v["jaw_max"]), colors=[YELLOW], radii=0.002, labels=["hover", "", ""]))
                rr.log("plan/grasp", rr.LineStrips3D(jaws(Tg, g["open"] / 100 * v["jaw_max"]), colors=[ORANGE], radii=0.002, labels=[f"grasp {g['object']}", "", ""]))
            else:
                rr.log("plan/hover", rr.Clear(recursive=True))
                rr.log("plan/grasp", rr.Clear(recursive=True))
            # where the tool point really went, and the jaws now
            if not trail or np.linalg.norm(trail[-1] - tcp[:3, 3]) > 0.002:
                trail.append(tcp[:3, 3])
            if len(trail) > 1:
                rr.log("trail", rr.LineStrips3D([np.array(trail)], colors=[CYAN], radii=0.001))
            rr.log("jaws_now", rr.LineStrips3D(jaws(tcp, v["gripper"] * v["jaw_max"]), colors=[ORANGE], radii=0.0015))
            if v["board"]:
                Tb = np.array(v["board"])
                rr.log("board", rr.Transform3D(translation=Tb[:3, 3], mat3x3=Tb[:3, :3]), rr.TransformAxes3D(0.05))

            watcher = "overhead" if "overhead" in v["cams"] else "scene"  # the camera that watches the gripper tag
            for name, c in v["cams"].items():
                K, (w, h) = np.array(c["K"]), c["size"]
                if name == watcher and look:  # tags are looked for twice a second, in the picture the viewer already has
                    tags = {k: q for k, q in detect(cv2.imdecode(np.frombuffer(c["jpeg"], np.uint8), cv2.IMREAD_GRAYSCALE)).items() if len(q) == 4}
                if c["T_world_cam"] is None:  # not calibrated: the picture only
                    rr.log(f"{name}/rgb", rr.EncodedImage(contents=c["jpeg"], media_type="image/jpeg"))
                else:
                    T = np.array(c["T_world_cam"])
                    rr.log(name, rr.Transform3D(translation=T[:3, 3], mat3x3=T[:3, :3]))
                    rr.log(f"{name}/rgb", rr.Pinhole(image_from_camera=K, resolution=[w, h], image_plane_distance=0.02 if name == "wrist" else 0.05),
                           rr.EncodedImage(contents=c["jpeg"], media_type="image/jpeg"))
                    if c["depth"] is not None:
                        dh, dw = c["depth"].shape  # smaller than the picture: the same camera, scaled
                        rr.log(f"{name}/depth", rr.Pinhole(image_from_camera=K * [[dw / w], [dh / h], [1]], resolution=[dw, dh]), rr.DepthImage(c["depth"].astype(np.float32), meter=1.0))
                if name == watcher:
                    ids = sorted(tags)
                    loops = [np.vstack([tags[i], tags[i][:1]]) for i in ids]
                    tcol = [ORANGE if i == v["gripper_tag"] else CYAN for i in ids]
                    lab = [("gripper tag " if i == v["gripper_tag"] else "tag ") + str(i - 100 if i >= 100 else i) for i in ids]
                    rr.log(f"{name}/rgb/tags", rr.LineStrips2D(loops, colors=tcol, labels=lab, show_labels=False, radii=3.0))
                    if c["T_world_cam"] is not None:  # in 3D: where each tag's outline meets the table (a tag on the gripper or on an object is higher than drawn)
                        flat = []
                        for i, lp in zip(ids, loops):
                            if i == v["gripper_tag"] and v.get("gripper_tag_corners"):  # the gripper tag rides high: drawn where the model puts it
                                flat.append(np.vstack([v["gripper_tag_corners"], v["gripper_tag_corners"][:1]]))
                                continue
                            d = (np.column_stack([(lp[:, 0] - K[0, 2]) / K[0, 0], (lp[:, 1] - K[1, 2]) / K[1, 1], np.ones(len(lp))])) @ T[:3, :3].T
                            flat.append(T[:3, 3] + d * ((z - T[2, 3]) / d[:, 2])[:, None])
                        rr.log("tags", rr.LineStrips3D(flat, colors=tcol, labels=lab, show_labels=False, radii=0.0008))
            last_look = t0 if look else last_look
            time.sleep(max(0.0, 1.0 / hz - (time.time() - t0)))
