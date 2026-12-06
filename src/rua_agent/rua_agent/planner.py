"""FLASK in place of cuRobo: collision-free joint-space plans, the collision scene and the held object, checked by VAMP's
sphere models (github.com/pairs-lab/flask_re; scripts/build_flask.py compiles our robots into it). FK and IK are here,
in float64 on the CPU (Chain): FLASK has no IK.

Plain data in and out: joint angles as {name: rad}, poses as 4x4 matrices or (pos, quat xyzw), objects as
(id, shape, size, 4x4 pose of the centre). One planner per arm: config/curobo/<robot>.yml has its spheres (fitted once by
cuRobo, data only now). The arms of a cell share one `World` (the objects); each sees the others as spheres where they are.

What MoveIt's allowed-collision matrix did, done here without one (VAMP has no per-link, per-object matrix):
  - the links that stand on the table (`table_links`) may touch it: the table's top is put just under their spheres;
  - the jaws may touch the object being grasped (`allow_touch`): that object is switched off as an obstacle entirely;
  - a held object may touch the gripper: VAMP checks what a tool carries against the scene only, never against its arm.
"""

import sys
from pathlib import Path

import numpy as np
import yaml

from . import geometry as G

ROOT = Path(__file__).resolve().parents[3]   # the repo (src/rua_agent/rua_agent/planner.py)
sys.path.insert(0, str(ROOT / "third_party" / "flask_re"))   # ponytail: flask_re is built in place (pixi run flask-build), not installed


def _T(el):
    from scipy.spatial.transform import Rotation
    o = el.find("origin") if el is not None else None
    T = np.eye(4)
    if o is not None:
        T[:3, :3] = Rotation.from_euler("xyz", [float(v) for v in o.get("rpy", "0 0 0").split()]).as_matrix()
        T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
    return T


def _set_T(el, T):
    import xml.etree.ElementTree as E
    from scipy.spatial.transform import Rotation
    o = el.find("origin")
    if o is None:
        o = E.SubElement(el, "origin")
    o.set("xyz", " ".join(f"{v:.9g}" for v in T[:3, 3]))
    o.set("rpy", " ".join(f"{v:.9g}" for v in Rotation.from_matrix(T[:3, :3]).as_euler("xyz")))


def principal_axes(xml):
    """Chain takes only joint axes along +-x, y or z (as cuRobo did); the ElRobot's CAD export tilts them by up to 1 deg. Each tilted joint
    is rewritten exactly: its origin turned by R (z onto the axis), the axis z, and everything placed in its child link
    (visuals, collisions, inertia, the joints below) turned back by R^T. Only that link's frame turns, about the joint;
    every other frame, the tool and the cameras included, stays where it was."""
    import xml.etree.ElementTree as E
    from scipy.spatial.transform import Rotation
    r = E.fromstring(xml)
    for j in r.findall("joint"):
        a = j.find("axis")
        if a is None or j.get("type") == "fixed":
            continue
        ax = np.array([float(v) for v in a.get("xyz").split()])
        ax /= np.linalg.norm(ax)
        if np.isclose(np.abs(ax).max(), 1.0, atol=1e-9):
            continue
        R = np.eye(4)
        R[:3, :3] = Rotation.align_vectors([ax], [[0, 0, 1]])[0].as_matrix()   # R @ z = ax
        _set_T(j, _T(j) @ R)
        a.set("xyz", "0 0 1")
        child = j.find("child").get("link")
        link = next(l for l in r.findall("link") if l.get("name") == child)
        Rt = R.T
        for el in [*link.findall("visual"), *link.findall("collision"), *link.findall("inertial"),
                   *[k for k in r.findall("joint") if k.find("parent").get("link") == child]]:
            _set_T(el, Rt @ _T(el))
    return E.tostring(r, encoding="unicode")




class Chain:
    """Forward kinematics in float64 on the CPU, from a URDF whose joint axes all lie along x, y or z (principal_axes):
    the IK and calibration's least_squares differentiate it by steps of about 1e-8. `urdf`: a path, or the URDF's text."""

    def __init__(self, urdf):
        import xml.etree.ElementTree as E
        from scipy.spatial.transform import Rotation
        r = E.fromstring(urdf) if isinstance(urdf, str) and urdf.lstrip().startswith("<") else E.parse(urdf).getroot()
        self.joints = []   # in tree order: (name, parent, child, origin 4x4, type, axis index, sign, mimic (joint, mult, off))
        kids = {}
        for j in r.findall("joint"):
            o = j.find("origin")
            T = np.eye(4)
            if o is not None:
                T[:3, :3] = Rotation.from_euler("xyz", [float(v) for v in o.get("rpy", "0 0 0").split()]).as_matrix()
                T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
            a = j.find("axis")
            ax = np.array([float(v) for v in a.get("xyz").split()]) if a is not None else np.array([0, 0, 1.0])
            m = j.find("mimic")
            mim = (m.get("joint"), float(m.get("multiplier", 1)), float(m.get("offset", 0))) if m is not None else None
            kids.setdefault(j.find("parent").get("link"), []).append(
                (j.get("name"), j.find("parent").get("link"), j.find("child").get("link"), T, j.get("type"), int(np.argmax(np.abs(ax))), float(np.sign(ax[np.argmax(np.abs(ax))])), mim))
        children = {c for v in kids.values() for c in (k[2] for k in v)}
        self.root = next(l for l in kids if l not in children)
        todo = [self.root]
        while todo:
            for k in kids.get(todo.pop(), []):
                self.joints.append(k)
                todo.append(k[2])
        self.links = [self.root] + [k[2] for k in self.joints]

    def joints_to(self, link):
        """The moving joints from the root to `link`."""
        on = set(self.path(link))
        return [n for n, _, c, _, kind, *_ in self.joints if c in on and kind != "fixed"]

    def path(self, link):
        """The links from the root's child to `link`, in order along the chain."""
        up = {c: p for _, p, c, *_ in self.joints}
        out = [link]
        while up.get(out[-1], self.root) != self.root:
            out.append(up[out[-1]])
        return out[::-1]

    def fk(self, q: dict, lock=None):
        """{link: 4x4} for every link, in the root frame."""
        q = {**(lock or {}), **q}
        F = {self.root: np.eye(4)}
        for name, parent, child, T, kind, i, sgn, mim in self.joints:
            x = q.get(mim[0], 0.0) * mim[1] + mim[2] if mim else q.get(name, 0.0)   # a joint not given (another arm's gripper): 0
            M = np.eye(4)
            if kind in ("revolute", "continuous"):
                c, s_ = np.cos(sgn * x), np.sin(sgn * x)
                a, b = [(1, 2), (2, 0), (0, 1)][i]
                M[a, a], M[a, b], M[b, a], M[b, b] = c, -s_, s_, c
            elif kind == "prismatic":
                M[i, 3] = sgn * x
            F[child] = F[parent] @ T @ M
        return F




def _euler(T):
    """4x4 -> (centre, euler xyz) as VAMP's factories take them (R = Rz Ry Rx: scipy's extrinsic "xyz")."""
    from scipy.spatial.transform import Rotation
    return [float(v) for v in T[:3, 3]], [float(v) for v in Rotation.from_matrix(T[:3, :3]).as_euler("xyz")]


def fit_spheres(shape, size, T_rel):
    """Spheres (n, 4: x, y, z, r) inside a held object, in the tool frame: `shape` box | cylinder | sphere, `size` its
    full extents (a cylinder: [diameter, diameter, height] along its z), `T_rel` its centre in the tool frame.
    Each sphere 1 mm smaller than the object allows: an object resting on the table touches it exactly, and an exact
    touch reads as a collision (every lift after a grasp was refused once for that, with cuRobo)."""
    s = np.asarray(size, float)
    if shape == "sphere":
        c, r = np.zeros((1, 3)), s[0] / 2 - 0.001
    else:   # spheres as fat as the thinnest side allows, a grid at most one radius apart over the rest
        # ponytail: inscribed only, so a cube's corners go unchecked (a 3 cm cube: one 14 mm sphere). Upgrade: smaller spheres in the corners.
        r = s.min() / 2 - 0.001
        half = s / 2 - 0.001 - r   # how far a centre may go along each axis
        axes = [np.linspace(-h, h, int(np.ceil(2 * h / r)) + 1) if h > 1e-9 else [0.0] for h in half]
        c = np.array(np.meshgrid(*axes, indexing="ij")).reshape(3, -1).T
        if shape == "cylinder":
            c = c[np.hypot(c[:, 0], c[:, 1]) <= half[0] + 1e-9]
    return np.c_[(T_rel[:3, :3] @ c.T).T + T_rel[:3, 3], np.full(len(c), max(r, 0.001))]


class World:
    """What every arm of a cell plans against: the objects and what may touch what."""

    def __init__(self):
        self.objects = {}   # id -> (shape, size, T_centre in the world frame)
        self.off = set()    # ids switched off (allow_touch)
        self.pairs = set()  # {a, b} that may touch (allow_contact): only matters while one of them is held
        self.held = {}      # tcp -> (id, spheres (n, 4) in the tcp frame)


class Planner:
    def __init__(self, robot, tcp, touch_links=(), table_links=(), table_z=0.0, ik_tol=(0.002, 1.15), urdf=None, root=None, prefix="", world=None, live_urdf=None):
        """One arm. `robot`: config/curobo/<robot>.yml, and flask_repro._core.<robot> (its compiled sphere model). `tcp`:
        the tool link. ik_tol: (m, deg) an IK answer may miss by (the 5-joint SO-101 cannot reach every orientation).
        An arm of a cell: `urdf` the cell's (bases as calibrated), `root` its link the arm hangs from (the arm model's own
        root), `prefix` of its joint and link names there, `world` shared with the other arms (`peers`, set by the cell).
        `touch_links` is unused: what a tool holds is never checked against its own arm."""
        import warnings
        with warnings.catch_warnings():   # "type 'JointLimits' was already registered": expected, see JL below
            warnings.simplefilter("ignore", RuntimeWarning)
            from flask_repro import _core
        import xml.etree.ElementTree as E
        k = yaml.safe_load((ROOT / "config" / "curobo" / f"{robot}.yml").read_text())["kinematics"]
        P = lambda l: prefix + l  # noqa: E731
        self.m, self.core = getattr(_core, robot), _core
        self.chain = Chain(principal_axes(urdf) if urdf else ROOT / k["urdf_path"])
        if root:   # in a cell, this arm's part of the tree only: FK of all three arms in each IK step made one grasps() take minutes (6 Dec)
            mine = {root}
            for _, parent, child, *_ in self.chain.joints:   # tree order: a parent comes before its children
                if parent in mine:
                    mine.add(child)
            mine |= set(self.chain.path(root))
            self.chain.joints = [j for j in self.chain.joints if j[2] in mine]
            self.chain.links = [self.chain.root] + [j[2] for j in self.chain.joints]
        self.T_wb = self.chain.fk({})[root] if root else np.eye(4)
        self.T_bw = np.linalg.inv(self.T_wb)
        self.tcp, self.ik_tol = tcp, ik_tol
        self.lock = {P(j): v for j, v in (k.get("lock_joints") or {}).items()}
        self.joints = [j for j in self.chain.joints_to(tcp) if j not in self.lock]
        assert len(self.joints) == self.m.dimension, f"{robot}: {self.joints} vs a compiled model of {self.m.dimension} joints"
        lim = {P(j.get("name")): j.find("limit") for j in E.parse(ROOT / k["urdf_path"]).getroot().findall("joint") if j.find("limit") is not None}
        # the range from the robot's live URDF when given (its calibrated limits): the sphere model's own said 2.84 rad for
        # the SO-101's wrist roll, which stops at 0.98; a plan past it stalled the wrist and aborted (6 Dec)
        live = {j.get("name"): j.find("limit") for j in E.fromstring(live_urdf).findall("joint") if j.find("limit") is not None} if live_urdf else {}
        src = {j: live[j] if j in live else lim[j] for j in self.joints}   # not `or`: an Element without children is false
        self.limits = {j: (float(src[j].get("lower")), float(src[j].get("upper"))) for j in self.joints}
        self.vel_limits = {j: float(lim[j].get("velocity")) for j in self.joints}
        self.links = self.chain.path(tcp)   # the arm's links in order (what MoveIt's arm group listed): previews draw them
        self.spheres = {P(l): np.array([[*s["center"], s["radius"]] for s in ss if s["radius"] > 0]) for l, ss in k["collision_spheres"].items()}
        self.spheres = {l: S for l, S in self.spheres.items() if len(S)}
        self.axes = {n: (c, i, sgn) for n, _, c, _, kind, i, sgn, _ in self.chain.joints if n in self.joints}
        self.world = world or World()
        self.box = None   # (T, workspace): the harness's box the tool must stay in, T from this chain's root to the box's frame
        self.peers, self.now, self.margin, self.moving = [], dict, 0.0, None   # the other arms of a cell; where every joint is now (the harness's)
        # The table: its top just under the lowest sphere of the links that stand on it (MoveIt let them touch it)
        F = self.chain.fk({j: 0.0 for j in self.joints}, self.lock)
        low = [(F[l] @ [*c[:3], 1.0])[2] - c[3] for l in table_links if l in F and l in self.spheres for c in self.spheres[l]]
        self.table_top = min([table_z] + [z - 0.001 for z in low])
        # nanobind registers each JointLimits<n> once: the 7-joint arm's class is the Panda's (same C++ type)
        JL = next(getattr(_core, s).JointLimits for s in dir(_core) if getattr(getattr(_core, s), "dimension", None) == self.m.dimension and hasattr(getattr(_core, s), "JointLimits"))
        lo, hi = zip(*(self.limits[j] for j in self.joints))
        v = [self.vel_limits[j] for j in self.joints]
        # ponytail: accelerations are not in the URDF; 2 s to full speed. Only FLASK's own timing sees them (_time_path re-times).
        self.jl = JL(list(lo), list(hi), v, [x / 2 for x in v])
        self.jl.bound_validation_speed = True   # flask_re's default validation profile ('peak_speed')
        self.settings = _core.PlannerSettings()
        for key, val in dict(range=1.0, velocity_sample_scale=0.0, dynamic_domain=True, prefix_steering=False).items():   # flask_re's quick start
            setattr(self.settings, key, val)

    # ------------------------------------------------------------------ kinematics
    def fk(self, q: dict, links=None):
        """The tool's 4x4 pose (links None), or {link: 4x4}, in the frame of the chain's root. Float64."""
        F = self.chain.fk({j: float(v) for j, v in q.items()}, self.lock)
        return F[self.tcp] if links is None else {l: F[l] for l in links}

    def ik(self, pos, quat, seed: dict, collisions=True):
        """Joint angles (this arm's) putting the tool at pos/quat (xyzw), or None. Damped least squares from `seed`, then
        from seeds near it, then from anywhere in the limits (up to 32): the first answer within ik_tol, `margin` (rad)
        inside every joint's limits, and (`collisions`) clear of the scene. Each stops once inside half of ik_tol, as
        pick_ik does: near a singularity an exact answer is far away (a 5 mm step of a side grasp needed 0.36 rad on one
        joint; inside the tolerance, 0.055), and straight lines need the nearby one."""
        from scipy.spatial.transform import Rotation
        R_goal, p_goal = G.matrix_from_quat(quat), np.asarray(pos, float)
        w = self.ik_tol[0] / np.radians(self.ik_tol[1])   # metres per radian: both tolerances weigh the same
        lo, hi = (np.array(x) for x in zip(*(self.limits[j] for j in self.joints)))
        lo, hi = lo + self.margin, hi - self.margin   # kept inside the margin while solving: answers clipped at a limit
        base = {**self.now(), **seed}                  # and refused after were all it found (a top-down grasp, 6 Dec)

        def solve(x):
            best, stall = np.inf, 0
            for _ in range(200):
                F = self.chain.fk({**base, **dict(zip(self.joints, x))}, self.lock)
                T = F[self.tcp]
                r = np.concatenate([T[:3, 3] - p_goal, w * Rotation.from_matrix(T[:3, :3] @ R_goal.T).as_rotvec()])
                if np.linalg.norm(r[:3]) < self.ik_tol[0] / 2 and np.linalg.norm(r[3:]) < self.ik_tol[0] / 2:
                    return x
                best, stall = (np.linalg.norm(r), 0) if np.linalg.norm(r) < 0.99 * best else (best, stall + 1)
                if stall >= 15:   # no headway in 15 steps (out of reach, a limit, a local minimum): the next seed. Failing seeds
                    return None   # ran all 200 steps, and a grasps() out of reach held the server for minutes (6 Dec)
                J = []   # geometric Jacobian: a revolute joint turns the tool about its axis a, through its origin o
                for j in self.joints:
                    c, i, sgn = self.axes[j]
                    a = F[c][:3, i] * sgn
                    J.append(np.concatenate([np.cross(a, T[:3, 3] - F[c][:3, 3]), w * a]))
                J = np.array(J).T
                dx = -J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), r)
                x = np.clip(x + dx * min(1.0, 0.2 / max(np.abs(dx).max(), 1e-12)), lo, hi)   # steps capped at 0.2 rad
            return None

        rng = np.random.default_rng()
        envs = self._envs({}) if collisions else []   # once: the same scene for every seed (85 ms with another arm running)
        x0 = np.clip([base.get(j, 0.0) for j in self.joints], lo, hi)
        # the seed itself, then 15 near it, then 16 anywhere: of the first group that solves, the answer nearest the seed.
        # The first answer of any seed was taken before: from `ready` a hover 7 cm away came back with joint 2 turned
        # 91 deg, and the real orange's controller aborted the swing (PATH_TOLERANCE_VIOLATED, 6 Dec)
        for seeds in ([x0], [np.clip(x0 + rng.normal(0, 0.1, len(x0)), lo, hi) for _ in range(15)], [rng.uniform(lo, hi) for _ in range(16)]):
            found = [x for x in map(solve, seeds) if x is not None and all(self.m.validate(e, x.tolist()) for e in envs)]   # inside the limits already
            if found:
                return dict(zip(self.joints, map(float, min(found, key=lambda x: np.abs(x - x0).max()))))
        return None

    # ------------------------------------------------------------------ the scene, as VAMP sees it
    def spheres_world(self, q: dict, held=True):
        """This arm's spheres, and those of what its tool holds, (n, 4) in the world frame, for joints q (the rest: now)."""
        F = self.chain.fk({**self.now(), **q}, self.lock)
        out = [np.c_[(F[l][:3, :3] @ S[:, :3].T).T + F[l][:3, 3], S[:, 3]] for l, S in self.spheres.items() if l in F]
        if held and self.tcp in self.world.held:
            S = self.world.held[self.tcp][1]
            out.append(np.c_[(F[self.tcp][:3, :3] @ S[:, :3].T).T + F[self.tcp][:3, 3], S[:, 3]])
        return np.concatenate(out)

    def _envs(self, q: dict):
        """The scenes a state of this arm must clear. While its tool holds something that may touch some things
        (allow_contact: the table, or objects), two: the arm against everything, without what it holds; and what it
        holds against everything but those (VAMP checks a held object along with its arm, in one scene)."""
        mine = self.world.held.get(self.tcp, (None,))[0]
        may = {x for pair in self.world.pairs if mine in pair for x in pair if x != mine}
        return [self._env(q, skip=may), self._env(q, held=False)] if may else [self._env(q)]

    def _env(self, q: dict, skip=(), held=True):
        """VAMP's scene for this arm, in its base frame: the table, the objects, the other arms (at their joints in q,
        else where they are now) and what this tool holds; less `skip` (ids, "table"). Built afresh: the other arms move.
        # ponytail: rebuilt per call (cuboids + ~130 spheres); cache on (world, peers' joints) if profiling shows it."""
        e, w = self.core.Environment(), self.world
        carried = {i for i, _ in w.held.values()}   # their spheres are their arms' (spheres_world)
        T = lambda X: self.T_bw @ X  # noqa: E731
        if "table" not in skip:
            e.add_cuboid(*_euler(T(_at([0.0, 0.0, self.table_top - 0.025]))), [1.5, 1.5, 0.025])
        for i, (shape, size, X) in w.objects.items():
            if i in w.off or i in carried or i in skip:
                continue
            c, eul = _euler(T(X))
            if shape == "cylinder":   # ponytail: a capsule, its rounded ends size[0]/2 past the cylinder's (VAMP's world has no flat-ended cylinder)
                e.add_capsule(c, eul, float(size[0]) / 2, float(size[2]))
            elif shape == "sphere":
                e.add_sphere(c, float(size[0]) / 2)
            else:
                e.add_cuboid(c, eul, [float(v) / 2 for v in size])
        for p in self.peers:   # where it stands, or all of the path it runs now; what it holds unless mine may touch that (assembly)
            S = p.moving if p.moving is not None else p.spheres_world(q, held=p.world.held.get(p.tcp, (None,))[0] not in skip)
            for x, y, z, r in np.c_[(self.T_bw[:3, :3] @ S[:, :3].T).T + self.T_bw[:3, 3], S[:, 3]]:
                e.add_sphere([float(x), float(y), float(z)], float(r))
        if held and self.tcp in w.held:   # in the tool frame: VAMP's end effector is the tool (build_flask.py)
            e.attach([list(map(float, s)) for s in w.held[self.tcp][1]])
        return e

    # ------------------------------------------------------------------ plans and checks
    def plan(self, q_start: dict, q_goal: dict):
        """A collision-free path of this arm's joints [(n, joints)] from q_start to q_goal, in steps of at most about
        0.01 rad (harness._time_path times it); or (None, reason). Other arms stand where q_start (or now) has them.
        The straight joint line if it is free, else FLASK's path around what is in the way."""
        envs = self._envs(q_start)
        e = envs[0]   # FLASK plans in the first; every point handed out clears them all
        free = lambda Q: all(self.m.count_collisions(x, Q.tolist())[0] == 0 for x in envs)  # noqa: E731
        a, b = ([float(q[j]) for j in self.joints] for q in (q_start, q_goal))
        if not free(np.array([a])):
            return None, "the start is in collision (with the scene, itself, or another arm)"
        if not free(np.array([b])):
            return None, "the goal is in collision (with the scene, itself, or another arm)"
        Q = np.linspace(a, b, max(2, int(np.ceil(np.abs(np.subtract(b, a)).max() / 0.01)) + 1))
        if free(Q) and self._inside(Q):   # the straight joint line when it is free: FLASK's sampled paths wander (a free 25 deg pan swung
            return Q, ""   # the other joints by 39 deg)
        from flask_repro.reference import Trajectory
        best = None
        for seed in range(1, 9):   # all 8 (~1 ms each), the shortest kept: a wandering path is a big reservation (reserve)
            d = self.m.plan(e, a, [b], self.jl, self.settings, seed, True, None)
            if not d["solved"]:
                continue
            Q = Trajectory(np.asarray(d["Q"]), np.asarray(d["V"]), np.asarray(d["T"]))
            Q = Q.evaluate(np.linspace(0.0, Q.duration(), 2000))[0]
            arc = np.concatenate([[0.0], np.cumsum(np.abs(np.diff(Q, axis=0)).max(axis=1))])
            Q = Q[np.unique(np.searchsorted(arc, np.linspace(0.0, arc[-1], max(2, int(np.ceil(arc[-1] / 0.01)) + 1))).clip(0, len(Q) - 1))]
            Q[0], Q[-1] = a, b
            if (best is None or arc[-1] < best[0]) and free(Q) and self._inside(Q):   # every point we hand out, checked (FLASK's own check is per edge)
                best = arc[-1], Q
        return (best[1], "") if best else (None, "no collision-free path found")

    def _inside(self, Q):
        """The tool in the workspace box at every point of Q: the harness refuses a plan that leaves it, so a seed that
        does is no answer (6 Dec: the shortest of the 8 went over the top, to z 0.354, and the plan was refused)."""
        if self.box is None:
            return True
        T, ws = self.box
        return all(G.in_box(T[:3, :3] @ self.fk(dict(zip(self.joints, x)))[:3, 3] + T[:3, 3], ws) for x in Q)

    def valid_path(self, path):
        """valid() for every point of a path [{joint: rad}] of this arm, the other arms where they stand or run now."""
        Q = np.array([[float({**self.now(), **q}[j]) for j in self.joints] for q in path])
        lo, hi = (np.array(x) for x in zip(*(self.limits[j] for j in self.joints)))
        lo, hi = np.minimum(lo, Q[0]), np.maximum(hi, Q[0])   # a start past a limit (a servo stalled at its stop, 6 Dec): back in, never further out
        return bool(np.all((Q >= lo - 1e-6) & (Q <= hi + 1e-6))) and all(self.m.count_collisions(e, Q.tolist())[0] == 0 for e in self._envs({}))

    def reserve(self, path=None):
        """While this arm runs a path [{joint: rad}], the other arms see all of it as taken: its spheres (and what it holds)
        at points at most 0.03 rad apart. None: it stands again.
        # ponytail: the whole path until it ends; upgrade: free what is behind the arm as it goes."""
        if path is None:
            self.moving = None
            return
        Q = np.array([[float({**self.now(), **q}[j]) for j in self.joints] for q in path])
        arc = np.concatenate([[0.0], np.cumsum(np.abs(np.diff(Q, axis=0)).max(axis=1))])
        idx = np.unique(np.r_[np.searchsorted(arc, np.arange(0.0, arc[-1], 0.03)), len(Q) - 1])
        S = np.concatenate([self.spheres_world(dict(zip(self.joints, Q[i]))) for i in idx])
        # neighbouring samples' spheres all but coincide, and VAMP's add_sphere re-sorts (n spheres cost n^2): one per 5 mm
        # cell, the largest, grown by the cell's diagonal so it still covers the others there (8.7 mm spare round a moving arm)
        S = S[np.argsort(-S[:, 3])]
        _, keep = np.unique(np.floor(S[:, :3] / 0.005), axis=0, return_index=True)
        self.moving = S[keep] + [0, 0, 0, 0.005 * 3 ** 0.5]

    def valid(self, q: dict):
        """(ok, why): this arm at q (its joints; other arms' joints in q too, else where they are now) clear of the
        scene, of itself and of the other arms, and inside its joint limits."""
        x = [float({**self.now(), **q}[j]) for j in self.joints]
        inside = all(self.limits[j][0] - 1e-6 <= v <= self.limits[j][1] + 1e-6 for j, v in zip(self.joints, x))
        ok = inside and all(self.m.validate(e, x) for e in self._envs(q))
        return ok, [] if ok else [("robot", "the scene, itself, another arm or a joint limit")]

    # ------------------------------------------------------------------ the scene's changes (a cell: every arm's)
    def set_objects(self, changed=(), gone=()):
        """`changed`: [(id, shape, size, T_centre)] added or moved; `gone`: ids taken out."""
        for i in gone:
            self.world.objects.pop(i, None)
            self.world.off.discard(i)
            self.world.pairs = {p for p in self.world.pairs if i not in p}   # a new object of that id starts with no permissions
        for i, shape, size, T in changed:
            self.world.objects[i] = (shape, np.asarray(size, float), np.asarray(T, float))

    def clear(self):
        w = self.world
        w.objects.clear()
        w.off.clear()
        w.pairs.clear()
        w.held.clear()

    def enable(self, i, on=True):
        """# ponytail: allow_touch switches the object off as an obstacle for every link, not just the jaws (VAMP has no
        per-link ACM). Ceiling: while allowed, the arm may pass through it anywhere; upgrade: per-link sphere masks."""
        (self.world.off.discard if on else self.world.off.add)(i)

    def attach(self, i, T_rel, q=None):
        """Carry object `i` with this tool: T_rel its centre in the tcp frame. (q: unused, the callers' old signature.)"""
        shape, size, _ = self.world.objects[i]
        self.world.held[self.tcp] = (i, np.asarray(fit_spheres(shape, size, np.asarray(T_rel, float)), float))

    def detach(self):
        self.world.held.pop(self.tcp, None)

    def allow_pair(self, a, b, allowed=True):
        """Two things that may touch ("table" or object ids). Objects do not collide with each other here, only with the
        arms: this matters while one of them is held (its spheres are its arm's then), and the other is skipped for it."""
        (self.world.pairs.add if allowed else self.world.pairs.discard)(frozenset((a, b)))


def _at(p):
    T = np.eye(4)
    T[:3, 3] = p
    return T
