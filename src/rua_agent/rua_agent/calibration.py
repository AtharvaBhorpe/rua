"""Calibration procedures: move the arm, take pictures, solve, save. Ported from so101-amp
(amp101/calib/procedures.py, Apache-2.0, Copyright 2026 Atharva Bhorpe); here every move is planned
and collision-checked by MoveIt like any other. Each runs on the real arm and in the practice world,
and each can be run by the agent itself (`ep.calibrate_scene()`).

Order on a new setup (README "Calibration"):
  0. motors             pixi run elrobot-calibrate (once per arm), and the cameras' lens calibration
  1. calibrate_scene    the scene camera and the robot together: a marker on the gripper at ~30 arm
                        poses -> camera pose in the base frame, joint offsets; and the table board
  2. calibrate_depth    what stereo depth reads too far on the bare table (depth cameras only)
  3. calibrate_wrist    the wrist camera's mount: tags on the table seen from ~20 poses
  check_calibration     any time: the model's gripper marker against the camera's, no motion
  relocalize_camera     after the tripod moved: one picture of the board, no motion

Results live in <workdir>/calib/<robot>/ as JSON (calibration_store.py); back that folder up before redoing a step.
"""

import time

import numpy as np

from .perception import boxes as P
from .perception import geom, solve
from .perception.markers import Board, TagField, detect, square_corners
from .cameras import _quad
from .scene import HarnessError


def next_view(cands, samples, fk, model, marker):
    """The next calibration pose: the first of `cands` (an iterator of joint poses) worth a picture, or None when they run out.
    `samples`: the gripper marker's sightings so far ({"q", "corners"}); `fk(q)`: the tool pose, joint offsets left out (they are
    being solved); `model`: the watching camera's lens; `marker`: the config's gripper_marker (size, and normal_tcp if known)."""
    rough = solve.rough_camera(model, [fk(s["q"]) for s in samples], [s["corners"] for s in samples], marker["size"]) if len(samples) >= 4 else None
    up = marker.get("normal_tcp")  # which way the marker faces on the tool, if the config says: a tripod camera sees it when it faces up
    for q in cands:
        T = fk(q)
        if rough is not None:
            # the camera's rough place is known: choose poses that turn the gripper marker towards it and keep it in the picture
            T_bc, n = rough
            uv, z = model.project(geom.inv(T_bc), T[:3, 3][None])
            if (T[:3, :3] @ n) @ geom.unit(T_bc[:3, 3] - T[:3, 3]) < 0.45 or z[0] <= 0 or not (40 < uv[0, 0] < model.size[0] - 40 and 40 < uv[0, 1] < model.size[1] - 40):
                continue
        elif up is not None and (T[:3, :3] @ up)[2] < 0.5:
            continue
        return q
    return None


class CalibMixin:
    # ------------------------------------------------------------------ state and files
    def _init_calib(self):
        self.T_tcp_marker = self.T_base_board = None
        self.calib = self.world.calibration_store(self.workdir / "calib" / self.cfg_name)
        got = self.calib.load()
        # The files are in the arm's own frame, as its own stack wrote them. In the cell, what stands on the table is moved
        # into the cell frame through this arm's base pose (the identity for one arm alone); the wrist camera is on the tool.
        for f, cam, key in (("scene_camera", "scene", "T_base_cam"), ("overhead_camera", "overhead", "T_base_cam"), ("wrist_camera", "wrist", "T_tcp_cam")):
            if f in got and cam in self.cams:
                self.cams[cam].T = np.array(got[f][key]) if cam == "wrist" else self.T_wb @ np.array(got[f][key])
        if "robot" in got:
            self.arm.offsets, self.T_tcp_marker = np.array(got["robot"]["joint_offsets_rad"]), np.array(got["robot"]["T_tcp_marker"])
        if "table" in got:
            self.T_base_board = self.T_wb @ np.array(got["table"]["T_base_board"])
            self._table_at(got["table"]["table_z"])
        if "depth_bias" in got and "scene" in self.cams:
            self.cams["scene"].depth_bias = np.array(got["depth_bias"]["coef"])

    def _cal(self):
        c = self.world.calibration_targets(self.cfg.get("calibration"))  # the practice world has its own
        if not c:
            raise HarnessError("this robot's config has no `calibration` (gripper_marker, board)")
        return c

    def _board(self):
        b = self._cal().get("board")
        return Board(**b) if b else None

    def _q_arr(self):
        q = self.q_now()
        return np.array([q[j] for j in self.arm.joints])

    def _wrist_nominal(self):
        """The wrist camera's mount as the URDF has it: the first guess for calibrate_wrist."""
        link = self.cfg["perception"]["wrist"].get("link", "camera_optical_frame")
        q = self.q_now()
        return geom.inv(self.arm.pose(q)) @ self.arm.pose(q, links=[link])[link]

    # ------------------------------------------------------------------ poses
    def _table_at(self, z):
        """The table's measured height. The workspace's floor and ceiling are heights above the table, so they move with it."""
        ws = self.cfg.get("workspace")
        if ws:
            ws["z"] = [v + z - self.cfg["table_z"] for v in ws["z"]]   # the box is in the arm's own frame
        self.cfg["table_z"] = 0.0 if self.in_cell else z            # the cell frame lies on the table

    def _own_stack(self, what):
        """Calibration solves and saves in the arm's own frame: inside the cell it is refused."""
        if self.in_cell:
            raise HarnessError(f"{what} runs on the arm's own stack, not inside the cell: stop the cell, start {self.name}'s single-arm stack and "
                               f"`rua serve --robot {self.cfg_name}`, calibrate there, then `python scripts/cell_bases.py` and start the cell again. Tell the operator.")

    def _candidates(self, rng, n):
        """Joint poses spread over the workspace with the tool well above the table, for calibration views."""
        lo, hi = np.array([self.arm.limits[j] for j in self.arm.joints]).T * 0.9
        ws, tz, m = self.cfg["workspace"], self.cfg["table_z"], 0.02  # inside the box: the arm sags a little, and a plan may not start outside it
        for _ in range(n):
            q = rng.uniform(lo, hi)
            p = self.arm.pose(q)[:3, 3]
            if tz + 0.08 < p[2] < tz + 0.32 and max(0.05, ws["x"][0] + m) < p[0] < ws["x"][1] - m and ws["y"][0] + m < p[1] < ws["y"][1] - m and 0.10 < np.hypot(*p[:2]) < 0.36:
                yield q

    def _visit(self, q, speed):
        """A planned move to joint angles q (rad), then let the arm settle. False when MoveIt finds no safe way."""
        try:
            p = self.plan_joints([float(v) for v in q], speed, _kind="calibration view", _rad=True)
        except HarnessError:
            return False
        if not p["ok"]:
            return False
        self.execute(p)
        time.sleep(self.world.settle_s)
        return True

    # ------------------------------------------------------------------ 1. scene
    def calibrate_scene(self, n_poses=30, seed=0, solve_offsets=True, speed=None, max_rms_px=None):
        """The scene camera, the robot's joint offsets and the table board, from the gripper marker.
        **Moves the arm** through about `n_poses` poses (2 to 4 minutes). Clear the table of everything but the board first.
        With an overhead camera, that one watches the marker, and the scene camera is placed from the board at the end."""
        self._own_stack("calibrate_scene")
        name = "overhead" if "overhead" in self.cams else "scene"
        src, scene = self._cam(name, posed=False), self._cam("scene", posed=False)
        if self.scene.held:
            raise HarnessError("open the gripper and detach() first")
        c, board, model = self._cal(), self._board(), src.model
        if name == "overhead" and not board:
            raise HarnessError("with an overhead camera the scene camera is placed from the table board: set calibration.board")
        gm = c["gripper_marker"]
        rng = np.random.default_rng(seed)
        samples, boards, visited, second = [], [], 0, []   # second: the scene camera's sightings of the marker, when the overhead leads
        zero = np.zeros(len(self.arm.joints))
        old, scene.T = scene.T, None  # no perception through a pose that is being replaced
        try:
            self.execute(self.plan_named("ready", speed))

            def look():
                dets = detect(self.rgb(name), board)
                if gm["id"] in dets:
                    samples.append({"q": self._q_arr(), "corners": dets[gm["id"]]})
                if name == "overhead":  # the scene camera may see the marker too: both are solved together
                    d2 = detect(self.rgb("scene"))
                    if gm["id"] in d2:
                        second.append({"q": self._q_arr(), "corners": d2[gm["id"]]})
                if board:
                    T, rms, _ = solve.board_pose(model, board, dets, min_markers=3)
                    if T is not None and rms < 2.5 * max(1.0, model.size[0] / 1280):
                        boards.append(T)

            look()
            cands = self._candidates(rng, n_poses * 3000)
            while len(samples) < 0.8 * n_poses and visited < 3 * n_poses:
                q = next_view(cands, samples, lambda q: self.arm.pose(q, zero), model, gm)
                if q is None:
                    break
                if self._visit(q, speed):
                    visited += 1
                    look()
            self.execute(self.plan_named("ready", speed))
            free = [self.arm.joints.index(j) for j in c.get("offset_joints", [])] if solve_offsets else []
            try:
                out = solve.eye_to_hand(model, self.arm.pose, samples, gm["size"], zero, free)
            except ValueError as e:
                raise HarnessError(f"{e}. The camera saw the gripper marker in {len(samples)} of {visited + 1} poses: move the tripod so it sees the marker from the front, "
                                   "and check gripper_marker (id, size) in the config.")
            if board and not boards:
                raise HarnessError("the scene camera never saw the table board: is it in view, and are its sizes right in the config?")
            both = None
            if len(second) >= 6:
                both = solve.eye_to_hand_multi([(model, samples), (scene.model, second)], self.arm.pose, gm["size"], zero, free)
                if both["T_base_cam"][1] is not None:
                    out = {**out, "T_base_cam": both["T_base_cam"][0], "T_tcp_marker": both["T_tcp_marker"], "joint_offsets": both["joint_offsets"],
                           "rms_px": both["rms_px_per_camera"][0]}
                else:
                    both = None
            limit = max_rms_px or 4.0 * max(1.0, model.size[0] / 1280)   # max_rms_px: the operator accepts a worse fit, knowingly
            if out["rms_px"] > limit:
                raise HarnessError(f"calibration is poor ({out['rms_px']:.1f} px over {out['views_used']} views, limit {limit:.0f}) and was not kept: check the marker "
                                   "size in the config against a ruler, that the marker is flat and stuck firmly, the camera's lens calibration, and the joint directions")
            if name == "scene":
                old = out["T_base_cam"]
        finally:
            scene.T = old
        T_cam = out["T_base_cam"]
        self.arm.offsets, self.T_tcp_marker = out["joint_offsets"], out["T_tcp_marker"]
        report = {"rms_px": round(out["rms_px"], 2), "views_used": out["views_used"], "views_given": out["views_given"], "poses_visited": visited + 1,
                  "joint_offsets_deg": dict(zip(self.arm.joints, np.degrees(out["joint_offsets"]).round(2).tolist())),
                  "camera": name, "camera_pos": T_cam[:3, 3].round(4).tolist(), "board_views": len(boards)}
        self.calib.save(f"{name}_camera", {"T_base_cam": T_cam, "rms_px": out["rms_px"], "views": out["views_used"]})
        self.calib.save("robot", {"joint_offsets_rad": out["joint_offsets"], "T_tcp_marker": out["T_tcp_marker"]})
        if boards:
            self.T_base_board = solve.average_T([T_cam @ T for T in boards])
            table = solve.table_from_board(self.T_base_board, board.thickness)
            self.calib.save("table", {"T_base_board": self.T_base_board, **table, "board": c["board"]})
            report["table"] = {"table_z": round(table["table_z"], 4), "tilt_deg": round(table["tilt_deg"], 2)}
            if self.world.table_z is None:  # the practice world's table is where its config says
                self._table_at(table["table_z"])
                self._add_table()
        report["advice"] = self._advice_scene(report)
        if both is not None:  # the scene camera watched the marker too: its place comes from the same solve
            src.T, scene.T = T_cam, both["T_base_cam"][1]
            self.calib.save("scene_camera", {"T_base_cam": scene.T, "rms_px": both["rms_px_per_camera"][1], "views": both["views_used"][1]})
            report["scene_camera"] = {"solved_with_the_marker": True, "rms_px": round(both["rms_px_per_camera"][1], 2), "views_used": both["views_used"][1],
                                      "camera_pos": scene.T[:3, 3].round(4).tolist()}
            self.scene.clear()
            self._perceive()
            self._bump()
            return report
        if name == "overhead":
            src.T, scene.T = T_cam, None  # the scene camera's old place belonged to the old calibration
            self.calib.drop("scene_camera")
            try:
                report["scene_camera"] = self.relocalize_camera()
            except HarnessError as e:
                report["scene_camera"] = f"NOT placed, no perception yet: {e} Then run relocalize_camera()"
            return report
        self.scene.clear()  # what the old calibration put on the table is not to be trusted
        self._perceive()
        self._bump()
        return report

    @staticmethod
    def _advice_scene(r):
        if r["views_used"] < 12:
            return "few usable views: move the tripod so it sees the gripper marker from the front, and run again"
        if abs(r.get("table", {}).get("tilt_deg", 0)) > 3:
            return "the board looks tilted against the arm's base: is the board flat, and the arm screwed down level?"
        big = {j: d for j, d in r["joint_offsets_deg"].items() if abs(d) > 1.0}
        if big:
            ticks = {j: round(d * 4096 / 360) for j, d in big.items()}
            return (f"good, but joints read off by more than 1 deg: {big}. The harness now allows for these wherever it places the tool, seen or moved, "
                    f"but MoveIt still checks collisions by the encoders, and named poses and joint goals are the encoders' angles. Better to fold "
                    f"them into the servo zeros: in the arm's control and state yaml, subtract "
                    f"direction x {ticks} from each joint's center_tick, restart the arm and run this again (the offsets should then read near 0)")
        return "good"

    def relocalize_camera(self, cam_name="scene"):
        """Find a fixed camera from the table board alone: the scene camera after its tripod moved, or another camera
        ("overhead") placed for the first time. One picture, no motion."""
        self._own_stack("relocalize_camera")
        board = self._board()
        cam = self._cam(cam_name, posed=False)
        if self.T_base_board is None or board is None:
            raise HarnessError("the board's place on the table is not known yet: run calibrate_scene() once")
        Ts = []
        for _ in range(3):
            T, rms, _ = solve.relocalize(cam.model, board, detect(self.rgb(cam_name), board), self.T_base_board)
            if T is not None and rms < 2.5 * max(1.0, cam.model.size[0] / 1280):
                Ts.append(T)
        if not Ts:
            raise HarnessError(f"the {cam_name} camera cannot see enough of the board (3+ markers, 12+ ChArUco corners, or the whole checkerboard): clear the view and try again")
        T = solve.average_T(Ts)
        moved = None if cam.T is None else round(float(np.linalg.norm(T[:3, 3] - cam.T[:3, 3])) * 1000, 1)
        cam.T = T
        self.calib.save(f"{cam_name}_camera", {"T_base_cam": T, "relocalized": True})
        if cam_name != "scene":  # it does not perceive: nothing else changes
            return {"moved_mm": moved, "camera_pos": T[:3, 3].round(4).tolist()}
        self.scene.clear()
        self._perceive()
        self._bump()
        return {"moved_mm": moved, "check": self.check_calibration()}

    def check_calibration(self):
        """Where the model says the gripper marker is, against where every fixed camera that sees it puts it, right now
        (in the cell: every camera of the cell). ok when each is within 5 mm. No motion."""
        gm = self._cal()["gripper_marker"]
        if self.T_tcp_marker is None:
            return {"ok": None, "why": "no robot calibration yet: run calibrate_scene()"}
        pts = geom.apply(self.arm.pose(self.q_now()) @ self.T_tcp_marker, square_corners(gm["size"]))
        per = {}
        for name, src in self.cams.items():
            if src.on_tool or src.T is None:
                continue
            dets = detect(self.rgb(name))
            if gm["id"] not in dets:
                continue
            uv, z = src.model.project(geom.inv(src.T), pts)
            err = float(np.sqrt(np.mean(np.sum((uv - dets[gm["id"]]) ** 2, axis=1))))
            per[name] = {"error_px": round(err, 2), "error_mm": round(float(1000 * err * float(z.mean()) / src.model.K[0, 0]), 1)}
        if not per:
            return {"ok": None, "why": f"the gripper marker is not in view of any camera ({', '.join(n for n, c in self.cams.items() if not c.on_tool)}); move the arm so it faces one"}
        worst = max(per.values(), key=lambda r: r["error_mm"])
        return {"ok": bool(worst["error_mm"] < 5.0), **worst, "cameras": per}

    # ------------------------------------------------------------------ 2. depth
    def calibrate_depth(self, frames=12):
        """Stereo depth against the calibrated table: with the table bare (flat paper is fine), fit what
        depth reads too far, as a smooth function of the pixel, and remove it from every later depth(). No motion."""
        self._own_stack("calibrate_depth")
        cam = self._cam("scene")
        if not cam.has_depth:
            raise HarnessError("the scene camera has no depth (a webcam): nothing to calibrate")
        cam.depth_bias = None  # measure the raw depth, not what the old fit already corrected
        self._sync_world()
        with np.errstate(all="ignore"):
            d = np.nanmean([cam.depth() for _ in range(frames)], axis=0)
        m, T = cam.model, cam.T
        h, w = d.shape
        uv = np.column_stack([c.ravel() for c in np.meshgrid(np.arange(w), np.arange(h))]).astype(float)
        table = geom.apply(geom.inv(T), m.to_plane(T, uv, self.cfg["table_z"]))[:, 2].reshape(h, w)  # depth the bare table should read
        err = d - table
        ok = np.isfinite(err) & (np.abs(err - np.nanmedian(err)) < 0.015) & ~P.arm_mask(m, geom.inv(T), self.capsules(self.q_now()), d.shape, 40)
        if ok.mean() < 0.2:
            raise HarnessError("too little bare table in the depth image")
        A = _quad(h, w)
        coef = np.linalg.lstsq(A[ok.ravel()], err[ok], rcond=None)[0]
        left = err[ok] - A[ok.ravel()] @ coef
        cam.depth_bias = coef
        self.calib.save("depth_bias", {"coef": coef})
        return {"bias_mm_before": round(float(np.median(err[ok])) * 1000, 1), "spread_mm_before": round(float(err[ok].std()) * 1000, 1),
                "spread_mm_after": round(float(left.std()) * 1000, 1), "worst_mm_after": round(float(np.percentile(np.abs(left), 99)) * 1000, 1),
                "table_pixels_used": round(float(ok.mean()), 2)}

    # ------------------------------------------------------------------ 3. wrist camera
    def _survey_tags(self, size, frames=20):
        """Where the loose AprilTags on the table lie, from the calibrated scene camera: {id: (4, 3) base-frame
        corners}. Kept: tags that measure `size` on the table plane (one on an object or on the gripper does not)."""
        seen = {}
        for _ in range(frames):
            for k, c in detect(self.rgb()).items():
                seen.setdefault(k, []).append(c)
        tags = {}
        for k, cs in seen.items():
            if len(cs) < frames // 3:
                continue
            p = self.cams["scene"].model.to_plane(self.cams["scene"].T, np.mean(cs, axis=0), self.cfg["table_z"])
            if np.all(np.abs(np.linalg.norm(p - np.roll(p, 1, axis=0), axis=1) - size) < 0.0015):
                tags[k] = p
        return tags

    def calibrate_wrist(self, n_poses=20, seed=1, speed=None):
        """The wrist camera's mount on the gripper. **Moves the arm.** Targets: loose tags taped flat around the workspace
        (`calibration.table_tags`, surveyed by the scene camera first), or else the ChArUco or marker-grid board."""
        self._own_stack("calibrate_wrist")
        self._cam("scene")
        wrist = self._cam("wrist", posed=False)  # finding its mount is what this is for
        c, board = self._cal(), self._board()
        tt = c.get("table_tags")
        self.execute(self.plan_named("ready", speed))
        if tt:
            tags = self._survey_tags(float(tt["size"]))
            if len(tags) < 4:
                raise HarnessError(f"only {len(tags)} tags of {tt['size'] * 1000:.1f} mm found flat on the table; need 4+")
            self.calib.save("table_tags", {"tags": {str(k): v for k, v in tags.items()}})
        elif board is not None and not board.chess and self.T_base_board is not None:
            tags = {i: geom.apply(self.T_base_board, board.corners(i)) for i in board.ids}
        else:
            raise HarnessError("the wrist camera needs loose tags (calibration.table_tags) or a ChArUco or marker-grid board placed by calibrate_scene(): "
                               "close up it never sees a whole checkerboard")
        field, m = TagField(tags), wrist.model
        guess = wrist.T if wrist.T is not None else self._wrist_nominal()
        centres = np.array([np.mean(t, axis=0) for t in tags.values()])
        rng = np.random.default_rng(seed)
        samples, visited = [], 0
        want = 2 if len(centres) < 20 else 8  # tags in view, or a ChArUco board's single corners
        for q in self._candidates(rng, n_poses * 4000):
            if visited >= n_poses:
                break
            T_cb = geom.inv(self.arm.pose(q) @ guess)
            pc = geom.apply(T_cb, centres)
            near = (pc[:, 2] > 0.08) & (pc[:, 2] < 0.30)
            if near.sum() < want:
                continue
            uv, _ = m.project(T_cb, centres[near])
            if np.sum(np.all((uv > 100) & (uv < np.array(m.size) - 100), axis=1)) < want or not self._visit(q, speed):
                continue
            visited += 1
            samples.append({"q": self._q_arr(), "dets": detect(self.rgb("wrist"), None if tt else board)})
        self.execute(self.plan_named("ready", speed))
        try:
            out = solve.eye_in_hand(m, self.arm.pose, self.arm.offsets, field, samples)
        except ValueError as e:
            raise HarnessError(str(e))
        wrist.T = out["T_tcp_cam"]
        self.calib.save("wrist_camera", {"T_tcp_cam": out["T_tcp_cam"], "rms_px": out["rms_px"], "views": out["views_used"]})
        good = out["rms_px"] < 2.5 * max(1.0, m.size[0] / 640) and out["views_used"] >= 10
        return {"rms_px": round(out["rms_px"], 2), "views_used": out["views_used"], "views_given": len(samples),
                "moved_from_nominal_mm": round(float(np.linalg.norm(out["T_tcp_cam"][:3, 3] - self._wrist_nominal()[:3, 3])) * 1000, 1),
                "advice": "good" if good else "few or poor views: check the tags are in view, flat, and their size in the config"}
