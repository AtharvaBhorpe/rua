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

Results live in <workdir>/calib/<robot>/ as JSON; back that folder up before redoing a step.
"""

import json
import time

import numpy as np

from .perception import boxes as P
from .perception import geom, solve
from .perception.markers import Board, TagField, detect, square_corners
from .scene import HarnessError, _quad


class CalibMixin:
    # ------------------------------------------------------------------ state and files
    def _init_calib(self):
        self.joint_offsets = np.zeros(len(self.arm_joints))  # rad, added to the encoders' angles: where the joints really are
        self.T_tcp_marker = self.T_base_board = self.depth_bias = self.T_tcp_wrist = None
        self.calib_dir = self.workdir / "calib" / self.cfg_name
        if self.world is not None:  # the practice world hands over its own (imperfect) calibration
            return
        got = {f.stem: json.loads(f.read_text()) for f in self.calib_dir.glob("*.json")}
        if "scene_camera" in got:
            self.T_base_cam = np.array(got["scene_camera"]["T_base_cam"])
        if "overhead_camera" in got:
            self.T_base_overhead = np.array(got["overhead_camera"]["T_base_cam"])
        if "robot" in got:
            self.joint_offsets, self.T_tcp_marker = np.array(got["robot"]["joint_offsets_rad"]), np.array(got["robot"]["T_tcp_marker"])
        if "table" in got:
            self.T_base_board, self.cfg["table_z"] = np.array(got["table"]["T_base_board"]), got["table"]["table_z"]
        if "depth_bias" in got:
            self.depth_bias = np.array(got["depth_bias"]["coef"])
        if "wrist_camera" in got:
            self.T_tcp_wrist = np.array(got["wrist_camera"]["T_tcp_cam"])
        print(f"calibration from {self.calib_dir}: {sorted(got) or 'none yet (no perception until calibrate_scene has run)'}", flush=True)

    def _save(self, name, data):
        if self.world is not None:
            return None
        self.calib_dir.mkdir(parents=True, exist_ok=True)
        f = self.calib_dir / f"{name}.json"
        f.write_text(json.dumps({**data, "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=1,
                                default=lambda v: v.tolist() if isinstance(v, np.ndarray) else v.item()))
        return str(f)

    def _cal(self):
        c = self.cfg.get("calibration")
        if self.world is not None:  # the practice world has its own targets
            if not self.world.targets:
                raise HarnessError("the practice world shows no calibration targets: sim_setup(targets=True)")
            c = {"offset_joints": (c or {}).get("offset_joints", []), **self.world.calibration}
        if not c:
            raise HarnessError("this robot's config has no `calibration` (gripper_marker, board)")
        return c

    def _board(self):
        b = self._cal().get("board")
        return Board(**b) if b else None

    def _q_arr(self):
        q = self.q_now()
        return np.array([q[j] for j in self.arm_joints])

    def _fk_off(self, q, offsets):
        """The tool's pose for encoder angles q (arm order) with joint offsets added: what solve.py calls `fk`."""
        return self.fk(dict(zip(self.arm_joints, np.asarray(q) + offsets)))

    def _q_cal(self, q: dict) -> dict:
        """Joint angles with the calibrated offsets added."""
        return {**q, **{j: q[j] + o for j, o in zip(self.arm_joints, self.joint_offsets)}}

    def _wrist_nominal(self):
        """The wrist camera's mount as the URDF has it: the first guess for calibrate_wrist."""
        link = self.cfg["perception"]["wrist"].get("link", "camera_optical_frame")
        q = self.q_now()
        return geom.inv(self.fk(q)) @ self.fk(q, [link])[link]

    # ------------------------------------------------------------------ poses
    def _candidates(self, rng, n):
        """Joint poses spread over the workspace with the tool well above the table, for calibration views."""
        lo, hi = np.array([self.limits[j] for j in self.arm_joints]).T * 0.9
        ws, tz, m = self.cfg["workspace"], self.cfg["table_z"], 0.02  # inside the box: the arm sags a little, and a plan may not start outside it
        for _ in range(n):
            q = rng.uniform(lo, hi)
            p = self._fk_off(q, self.joint_offsets)[:3, 3]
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
        time.sleep(0.5 if self.world is None else 0.0)
        return True

    # ------------------------------------------------------------------ 1. scene
    def calibrate_scene(self, n_poses=30, seed=0, solve_offsets=True, speed=None):
        """The scene camera, the robot's joint offsets and the table board, from the gripper marker.
        **Moves the arm** through about `n_poses` poses (2 to 4 minutes). Clear the table of everything but the board first.
        With an overhead camera, that one watches the marker, and the scene camera is placed from the board at the end."""
        name = "overhead" if self.overhead is not None else "scene"
        src = self._cam(name, posed=False)
        if self.held:
            raise HarnessError("open the gripper and detach() first")
        c, board, model = self._cal(), self._board(), src.model
        if name == "overhead" and not board:
            raise HarnessError("with an overhead camera the scene camera is placed from the table board: set calibration.board")
        gm = c["gripper_marker"]
        rng = np.random.default_rng(seed)
        samples, boards, visited = [], [], 0
        zero = np.zeros(len(self.arm_joints))
        old, self.T_base_cam = self.T_base_cam, None  # no perception through a pose that is being replaced
        try:
            self.execute(self.plan_named("ready", speed))

            def look():
                dets = detect(self.rgb(name), board)
                if gm["id"] in dets:
                    samples.append({"q": self._q_arr(), "corners": dets[gm["id"]]})
                if board:
                    T, rms, _ = solve.board_pose(model, board, dets, min_markers=3)
                    if T is not None and rms < 2.5 * max(1.0, model.size[0] / 1280):
                        boards.append(T)

            look()
            aimed = 0
            up = gm.get("normal_tcp")  # which way the marker faces on the tool, if the config says: a tripod camera sees it when it faces up
            for q in self._candidates(rng, n_poses * 3000):
                if len(samples) >= 0.8 * n_poses or visited >= 3 * n_poses:
                    break
                T = self._fk_off(q, zero)
                if len(samples) >= 4:
                    # the camera's rough place is known: choose poses that turn the gripper marker towards it and keep it in the picture
                    if len(samples) != aimed:
                        aimed = len(samples)
                        T_bc, n = solve.rough_camera(model, [self._fk_off(s["q"], zero) for s in samples], [s["corners"] for s in samples], gm["size"])
                    uv, z = model.project(geom.inv(T_bc), T[:3, 3][None])
                    if (T[:3, :3] @ n) @ geom.unit(T_bc[:3, 3] - T[:3, 3]) < 0.45 or z[0] <= 0 or not (40 < uv[0, 0] < model.size[0] - 40 and 40 < uv[0, 1] < model.size[1] - 40):
                        continue
                elif up is not None and (T[:3, :3] @ up)[2] < 0.5:
                    continue
                if self._visit(q, speed):
                    visited += 1
                    look()
            self.execute(self.plan_named("ready", speed))
            free = [self.arm_joints.index(j) for j in c.get("offset_joints", [])] if solve_offsets else []
            try:
                out = solve.eye_to_hand(model, self._fk_off, samples, gm["size"], zero, free)
            except ValueError as e:
                raise HarnessError(f"{e}. The camera saw the gripper marker in {len(samples)} of {visited + 1} poses: move the tripod so it sees the marker from the front, "
                                   "and check gripper_marker (id, size) in the config.")
            if board and not boards:
                raise HarnessError("the scene camera never saw the table board: is it in view, and are its sizes right in the config?")
            limit = 4.0 * max(1.0, model.size[0] / 1280)
            if out["rms_px"] > limit:
                raise HarnessError(f"calibration is poor ({out['rms_px']:.1f} px over {out['views_used']} views, limit {limit:.0f}) and was not kept: check the marker "
                                   "size in the config against a ruler, that the marker is flat and stuck firmly, the camera's lens calibration, and the joint directions")
            if name == "scene":
                old = out["T_base_cam"]
        finally:
            self.T_base_cam = old
        T_cam = out["T_base_cam"]
        self.joint_offsets, self.T_tcp_marker = out["joint_offsets"], out["T_tcp_marker"]
        report = {"rms_px": round(out["rms_px"], 2), "views_used": out["views_used"], "views_given": out["views_given"], "poses_visited": visited + 1,
                  "joint_offsets_deg": dict(zip(self.arm_joints, np.degrees(out["joint_offsets"]).round(2).tolist())),
                  "camera": name, "camera_pos": T_cam[:3, 3].round(4).tolist(), "board_views": len(boards)}
        self._save(f"{name}_camera", {"T_base_cam": T_cam, "rms_px": out["rms_px"], "views": out["views_used"]})
        self._save("robot", {"joint_offsets_rad": out["joint_offsets"], "T_tcp_marker": out["T_tcp_marker"]})
        if boards:
            self.T_base_board = solve.average_T([T_cam @ T for T in boards])
            table = solve.table_from_board(self.T_base_board, board.thickness)
            self._save("table", {"T_base_board": self.T_base_board, **table, "board": c["board"]})
            report["table"] = {"table_z": round(table["table_z"], 4), "tilt_deg": round(table["tilt_deg"], 2)}
            if self.world is None:  # the practice world's table is where its config says
                self.cfg["table_z"] = table["table_z"]
                self._add_table()
        report["advice"] = self._advice_scene(report)
        if name == "overhead":
            self.T_base_overhead, self.T_base_cam = T_cam, None  # the scene camera's old place belonged to the old calibration
            (self.calib_dir / "scene_camera.json").unlink(missing_ok=True)
            try:
                report["scene_camera"] = self.relocalize_camera()
            except HarnessError as e:
                report["scene_camera"] = f"NOT placed, no perception yet: {e} Then run relocalize_camera()"
            return report
        self.tracker = P.Tracker()  # what the old calibration put on the table is not to be trusted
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
            return (f"good, but joints read off by more than 1 deg: {big}. The harness now uses these for what it sees, but MoveIt still moves by the "
                    f"encoders, so the tool lands off by that much. Fold them into the servo zeros: in the arm's control and state yaml, subtract "
                    f"direction x {ticks} from each joint's center_tick, restart the arm and run this again (the offsets should then read near 0)")
        return "good"

    def relocalize_camera(self):
        """The tripod moved: find the scene camera again from the table board alone. One picture, no motion."""
        board = self._board()
        self._cam("scene", posed=False)
        if self.T_base_board is None or board is None:
            raise HarnessError("the board's place on the table is not known yet: run calibrate_scene() once")
        Ts = []
        for _ in range(3):
            T, rms, _ = solve.relocalize(self.cam_model, board, detect(self.rgb(), board), self.T_base_board)
            if T is not None and rms < 2.5 * max(1.0, self.cam_model.size[0] / 1280):
                Ts.append(T)
        if not Ts:
            raise HarnessError("the scene camera cannot see enough of the board (3+ markers, 12+ ChArUco corners, or the whole checkerboard): clear the view and try again")
        T = solve.average_T(Ts)
        moved = None if self.T_base_cam is None else round(float(np.linalg.norm(T[:3, 3] - self.T_base_cam[:3, 3])) * 1000, 1)
        self.T_base_cam = T
        self._save("scene_camera", {"T_base_cam": T, "relocalized": True})
        self.tracker = P.Tracker()
        self._perceive()
        self._bump()
        return {"moved_mm": moved, "check": self.check_calibration()}

    def check_calibration(self):
        """Where the model says the gripper marker is, against where the camera sees it, right now. No motion."""
        gm = self._cal()["gripper_marker"]
        name = "overhead" if self.overhead is not None else "scene"  # the camera that watches the marker
        src = self._cam(name)
        if self.T_tcp_marker is None:
            return {"ok": None, "why": "no robot calibration yet: run calibrate_scene()"}
        dets = detect(self.rgb(name))
        if gm["id"] not in dets:
            return {"ok": None, "why": "the gripper marker is not in view; move the arm so it faces the camera"}
        pts = geom.apply(self._fk_off(self._q_arr(), self.joint_offsets) @ self.T_tcp_marker, square_corners(gm["size"]))
        uv, z = src.model.project(geom.inv(self.T_base_overhead if name == "overhead" else self.T_base_cam), pts)
        err = float(np.sqrt(np.mean(np.sum((uv - dets[gm["id"]]) ** 2, axis=1))))
        mm = 1000 * err * float(z.mean()) / src.model.K[0, 0]
        return {"ok": bool(mm < 5.0), "error_px": round(err, 2), "error_mm": round(float(mm), 1)}

    # ------------------------------------------------------------------ 2. depth
    def calibrate_depth(self, frames=12):
        """Stereo depth against the calibrated table: with the table bare (flat paper is fine), fit what
        depth reads too far, as a smooth function of the pixel, and remove it from every later depth(). No motion."""
        cam = self._cam("scene")
        if not cam.has_depth:
            raise HarnessError("the scene camera has no depth (a webcam): nothing to calibrate")
        self._sync_world()
        with np.errstate(all="ignore"):
            d = np.nanmean([cam.depth() for _ in range(frames)], axis=0)
        m, T = self.cam_model, self.T_base_cam
        h, w = d.shape
        uv = np.column_stack([c.ravel() for c in np.meshgrid(np.arange(w), np.arange(h))]).astype(float)
        table = geom.apply(geom.inv(T), m.to_plane(T, uv, self.cfg["table_z"]))[:, 2].reshape(h, w)  # depth the bare table should read
        err = d - table
        ok = np.isfinite(err) & (np.abs(err - np.nanmedian(err)) < 0.015) & ~P.arm_mask(m, geom.inv(T), self.capsules(self._q_cal(self.q_now())), d.shape, 40)
        if ok.mean() < 0.2:
            raise HarnessError("too little bare table in the depth image")
        A = _quad(h, w)
        coef = np.linalg.lstsq(A[ok.ravel()], err[ok], rcond=None)[0]
        left = err[ok] - A[ok.ravel()] @ coef
        self.depth_bias = coef
        self._save("depth_bias", {"coef": coef})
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
            p = self.cam_model.to_plane(self.T_base_cam, np.mean(cs, axis=0), self.cfg["table_z"])
            if np.all(np.abs(np.linalg.norm(p - np.roll(p, 1, axis=0), axis=1) - size) < 0.0015):
                tags[k] = p
        return tags

    def calibrate_wrist(self, n_poses=20, seed=1, speed=None):
        """The wrist camera's mount on the gripper. **Moves the arm.** Targets: loose tags taped flat around the workspace
        (`calibration.table_tags`, surveyed by the scene camera first), or else the ChArUco or marker-grid board."""
        self._cam("scene")
        wrist = self._cam("wrist")
        c, board = self._cal(), self._board()
        tt = c.get("table_tags")
        self.execute(self.plan_named("ready", speed))
        if tt:
            tags = self._survey_tags(float(tt["size"]))
            if len(tags) < 4:
                raise HarnessError(f"only {len(tags)} tags of {tt['size'] * 1000:.1f} mm found flat on the table; need 4+")
            self._save("table_tags", {"tags": {str(k): v for k, v in tags.items()}})
        elif board is not None and not board.chess and self.T_base_board is not None:
            tags = {i: geom.apply(self.T_base_board, board.corners(i)) for i in board.ids}
        else:
            raise HarnessError("the wrist camera needs loose tags (calibration.table_tags) or a ChArUco or marker-grid board placed by calibrate_scene(): "
                               "close up it never sees a whole checkerboard")
        field, m = TagField(tags), wrist.model
        guess = self.T_tcp_wrist if self.T_tcp_wrist is not None else self._wrist_nominal()
        centres = np.array([np.mean(t, axis=0) for t in tags.values()])
        rng = np.random.default_rng(seed)
        samples, visited = [], 0
        want = 2 if len(centres) < 20 else 8  # tags in view, or a ChArUco board's single corners
        for q in self._candidates(rng, n_poses * 4000):
            if visited >= n_poses:
                break
            T_cb = geom.inv(self._fk_off(q, self.joint_offsets) @ guess)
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
            out = solve.eye_in_hand(m, self._fk_off, self.joint_offsets, field, samples)
        except ValueError as e:
            raise HarnessError(str(e))
        self.T_tcp_wrist = out["T_tcp_cam"]
        self._save("wrist_camera", {"T_tcp_cam": out["T_tcp_cam"], "rms_px": out["rms_px"], "views": out["views_used"]})
        good = out["rms_px"] < 2.5 * max(1.0, m.size[0] / 640) and out["views_used"] >= 10
        return {"rms_px": round(out["rms_px"], 2), "views_used": out["views_used"], "views_given": len(samples),
                "moved_from_nominal_mm": round(float(np.linalg.norm(out["T_tcp_cam"][:3, 3] - self._wrist_nominal()[:3, 3])) * 1000, 1),
                "advice": "good" if good else "few or poor views: check the tags are in view, flat, and their size in the config"}
