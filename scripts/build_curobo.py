"""Build cuRobo's model of an arm: the URDF from its xacro, collision spheres fitted to the meshes, the self-collision
ignore list, the gripper locked open. Writes config/curobo/<robot>.urdf and .yml (paths relative to the repo; planner.py
makes them absolute when it loads them). Run again when the xacro or the meshes change; commit the output.

    python scripts/build_curobo.py elrobot [--visualize]
"""

import argparse
import re
import subprocess
from pathlib import Path

import numpy as np
import torch
import yaml

ROOT = Path(__file__).resolve().parents[1]
ROBOTS = {   # xacro, the folder `package://` paths start in, joints locked (the gripper: open is the wider, safer shape)
    "elrobot": ("src/elrobot/elrobot_description/urdf/elrobot.urdf.xacro", "src/elrobot", {"gripper": 2.2028}, "base_link",
                "src/elrobot/elrobot_moveit_config/config/elrobot.srdf", "src/elrobot/elrobot_moveit_config/config/joint_limits.yaml"),
}


def srdf_pairs(path):
    """MoveIt's disabled pairs (Adjacent, Never): the same pairs are skipped by both planners. The sphere fit alone would keep
    some of them, e.g. the turntable bracket Joint_01_1 overlapping base_link by 0.3 to 1.2 mm at some joint_1 angles."""
    import xml.etree.ElementTree as E
    return [(d.get("link1"), d.get("link2")) for d in E.parse(ROOT / path).getroot().iter("disable_collisions")]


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
    """cuRobo takes only joint axes along +-x, y or z; the ElRobot's CAD export tilts them by up to 1 deg. Each tilted joint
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


def velocities(xml, path):
    """The joint speeds MoveIt planned with (its joint_limits.yaml, tighter than the URDF's servo maximum): the planner and
    the harness's timing (harness._time_path) both read them from the model."""
    import xml.etree.ElementTree as E
    lim = yaml.safe_load((ROOT / path).read_text())["joint_limits"]
    r = E.fromstring(xml)
    for j in r.findall("joint"):
        if j.get("name") in lim and j.find("limit") is not None and lim[j.get("name")].get("has_velocity_limits"):
            j.find("limit").set("velocity", str(lim[j.get("name")]["max_velocity"]))
    return E.tostring(r, encoding="unicode")


def check_same(xml_a, xml_b, n=20):
    """The rewrite moved nothing: every link at the same place for random joint angles, and every link but the turned ones
    (children of a moving joint) in the same pose. Returns the worst position error (m)."""
    import io
    import yourdfpy
    A, B = (yourdfpy.URDF.load(io.StringIO(x), load_meshes=False, build_collision_scene_graph=False) for x in (xml_a, xml_b))
    turned = {j.child for j in A.robot.joints if j.type != "fixed"}
    rng, worst = np.random.default_rng(0), 0.0
    for _ in range(n):
        q = [rng.uniform(A.joint_map[j].limit.lower, A.joint_map[j].limit.upper) for j in A.actuated_joint_names]
        A.update_cfg(q)
        B.update_cfg(q)
        for l in A.link_map:
            Ta, Tb = A.get_transform(l), B.get_transform(l)
            worst = max(worst, np.linalg.norm(Ta[:3, 3] - Tb[:3, 3]))
            assert l in turned or np.allclose(Ta, Tb, atol=1e-6), l
    assert worst < 1e-6, worst
    return worst


def main():
    a = argparse.ArgumentParser()
    a.add_argument("robot", choices=ROBOTS)
    a.add_argument("--visualize", action="store_true", help="show the spheres at http://localhost:8080")
    a = a.parse_args()
    xacro_path, assets, lock, base, srdf, limits = ROBOTS[a.robot]
    out = ROOT / "config" / "curobo"
    out.mkdir(parents=True, exist_ok=True)
    urdf = out / f"{a.robot}.urdf"
    xml = subprocess.run(["xacro", str(ROOT / xacro_path)], check=True, capture_output=True, text=True).stdout
    xml = re.sub(r"<!--.*?-->", "", xml, flags=re.S)   # without xacro's banner (it names this machine's paths)
    fixed = velocities(principal_axes(xml), limits)
    print(f"axes made principal; links moved at most {check_same(xml, fixed):.1e} m")
    urdf.write_text(fixed)

    from curobo.robot_builder import RobotBuilder
    np.random.seed(0)
    torch.manual_seed(0)
    b = RobotBuilder(urdf_path=str(urdf), asset_path=str(ROOT / assets))
    b.fit_collision_spheres(clip_links={base: ("z", 0.0)}, compute_metrics=True)   # the base stands on the table: no sphere below it
    # The fit is a stochastic optimiser and sometimes falls back to a few 2 mm spheres on a thin bracket (Joint_05: 0.3 %
    # covered), which leaves that link almost unchecked. Fit such a link again, denser, and keep the best cover.
    for link, m in list(b.link_metrics.items()):
        if link == base or m.coverage >= 0.8:
            continue
        best = (m.coverage, b._collision_spheres[link], m)
        for k in range(8):
            s = b.refit_link_spheres(link, sphere_density=2.0 + k / 2, compute_metrics=True)
            if b.link_metrics[link].coverage > best[0]:
                best = (b.link_metrics[link].coverage, s, b.link_metrics[link])
        b._collision_spheres[link], b._link_metrics[link] = best[1], best[2]
        if best[0] < 0.8:
            print(f"  WARNING {link}: best cover {100 * best[0]:.0f} %")
    b.compute_collision_matrix()
    for link, m in b.link_metrics.items():
        print(f"  {link:24s} {m.num_spheres:3d} spheres  cover {100 * m.coverage:5.1f} %  protrude {1000 * m.protrusion_dist_mean:4.1f} mm")
    yml = out / f"{a.robot}.yml"
    cfg = b.build()
    b.save(cfg, str(yml))
    d = yaml.safe_load(yml.read_text())
    k = d["kinematics"]
    k["urdf_path"], k["asset_root_path"] = str(urdf.relative_to(ROOT)), assets
    k["lock_joints"] = lock
    ign = k["self_collision_ignore"]
    links = set(k["collision_link_names"])
    for l1, l2 in srdf_pairs(srdf):
        if {l1, l2} <= links and l2 not in ign.get(l1, []) and l1 not in ign.get(l2, []):
            ign.setdefault(l1, []).append(l2)
    yml.write_text(yaml.safe_dump(d, sort_keys=False))
    print(f"{yml.relative_to(ROOT)}: {b.num_spheres} spheres on {len(b.collision_link_names)} links")
    if a.visualize:
        import time
        _v = b.visualize(cfg)
        while True:
            time.sleep(1)


if __name__ == "__main__":
    main()
