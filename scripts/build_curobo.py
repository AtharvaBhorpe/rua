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

from rua_agent.planner import principal_axes   # also used at run time, for a cell's model

ROOT = Path(__file__).resolve().parents[1]
ROBOTS = {   # xacro, the folder `package://` paths start in, joints locked (the gripper: open is the wider, safer shape)
    "elrobot": ("src/elrobot/elrobot_description/urdf/elrobot.urdf.xacro", "src/elrobot", {"gripper": 2.2028}, "base_link",
                "src/elrobot/elrobot_moveit_config/config/elrobot.srdf", "src/elrobot/elrobot_moveit_config/config/joint_limits.yaml"),
    "so101_pgripper": ("src/so_arm101_pgripper/src/so_arm101_pgripper_description/urdf/so_arm101_pgripper.urdf.xacro",
                       "src/so_arm101_pgripper/src", {"gripper": 0.0}, "base_link",
                       "src/so_arm101_pgripper/src/so_arm101_pgripper_moveit_config/config/so_arm101_pgripper.srdf",
                       "src/so_arm101_pgripper/src/so_arm101_pgripper_moveit_config/config/joint_limits.yaml"),
}


REST = {r: yaml.safe_load((ROOT / "src" / "rua_agent" / "config" / f"{r}.yaml").read_text())["named_poses"]["rest"] for r in ROBOTS}


def srdf_pairs(path):
    """MoveIt's disabled pairs (Adjacent, Never): the same pairs are skipped by both planners. The sphere fit alone would keep
    some of them, e.g. the turntable bracket Joint_01_1 overlapping base_link by 0.3 to 1.2 mm at some joint_1 angles."""
    import xml.etree.ElementTree as E
    return [(d.get("link1"), d.get("link2")) for d in E.parse(ROOT / path).getroot().iter("disable_collisions")]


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


def rest_pairs(d, rest, spread_deg=8.0):
    """Sphere pairs that overlap with the arm folded as it sits at start-up (`rest`, rad), or a few degrees either way on every
    joint (the real arms park up to 7 deg past it): the "Default" pairs of MoveIt's setup assistant. The arm is there, so
    the overlap is the spheres bulging past the meshes; kept, no plan could start from a parked arm (6 Dec: every arm of
    the cell refused even a 5 deg move, the ElRobot's forearm 22 mm into its upper arm). Returns [(link, link)]."""
    import itertools
    from curobo.kinematics import Kinematics, KinematicsCfg
    from curobo.types import JointState
    import copy
    k = dict(copy.deepcopy(d["kinematics"]), urdf_path=str(ROOT / d["kinematics"]["urdf_path"]), asset_root_path=str(ROOT / d["kinematics"]["asset_root_path"]))
    kin = Kinematics(KinematicsCfg.from_data_dict(k))
    names = kin.joint_names
    assert len(rest) == len(names), (rest, names)
    Q = np.array(rest) + np.radians(spread_deg) * np.array(list(itertools.product((-1, 0, 1), repeat=len(names))))
    sp = kin.compute_kinematics(JointState.from_position(torch.tensor(Q, device="cuda", dtype=torch.float32), joint_names=list(names))).robot_spheres
    sp = sp.view(len(Q), -1, 4).cpu().numpy()
    kc = kin.config.kinematics_config
    pairs, link = kin.config.self_collision_config.collision_pairs.cpu().numpy().astype(int), kc.link_sphere_idx_map.cpu().numpy()
    name = {v: n for n, v in kc.link_name_to_idx_map.items()}
    a, b = sp[:, pairs[:, 0]], sp[:, pairs[:, 1]]
    hit = ((a[..., 3] + b[..., 3] - np.linalg.norm(a[..., :3] - b[..., :3], axis=-1) > 0) & (a[..., 3] > 0) & (b[..., 3] > 0)).any(0)
    return sorted({tuple(sorted((name[link[i]], name[link[j]]))) for i, j in pairs[hit]})


def ignore(k, pairs):
    """Add (link, link) pairs to the yml's self_collision_ignore."""
    ign = k["self_collision_ignore"]
    for l1, l2 in pairs:
        if l2 not in ign.get(l1, []) and l1 not in ign.get(l2, []):
            ign.setdefault(l1, []).append(l2)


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
    links = set(k["collision_link_names"])
    ignore(k, [(l1, l2) for l1, l2 in srdf_pairs(srdf) if {l1, l2} <= links])
    ignore(k, rest_pairs(d, REST[a.robot]))
    yml.write_text(yaml.safe_dump(d, sort_keys=False))
    print(f"{yml.relative_to(ROOT)}: {b.num_spheres} spheres on {len(b.collision_link_names)} links")
    if a.visualize:
        import time
        _v = b.visualize(cfg)
        while True:
            time.sleep(1)


if __name__ == "__main__":
    main()
