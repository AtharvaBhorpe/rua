"""Grasps from a learned model, for objects that are not boxes: Contact-GraspNet (Sundermeyer et al., ICRA 2021), the PyTorch
port github.com/elchun/contact_graspnet_pytorch. It is kept outside this repo (RUA_GRASP_MODEL, default
~/Projects/contact_graspnet_pytorch): NVIDIA research code and weights, not for commercial use.

It was read before it ran (docs/timeline.md, 6 Dec): nothing on the inference path runs commands, uses the network or
writes files; its two pickles hold data only, and the weights load with weights_only=True. Trained for a Panda gripper
(8 cm): its predicted opening is not used (off by 4 to 22 mm in the practice world); grasps() measures the width from
the object's own points. Loaded per call and freed: the 8 GB GPU is shared with SAM 3 and cuRobo (about 2.4 GB, 3 s).
"""

import codecs
import os
import sys
import types
from pathlib import Path

import numpy as np

PANDA_TCP = 0.1034   # the Panda grasp frame is at the hand's base; between the finger pads is this far along its z


def propose(pc_cam, obj_pts, top=20):
    """Grasps on `obj_pts` (its points, camera frame, m) in the scene `pc_cam`: [(T_cam_tcp 4x4, score)], best first.
    The tool frame as ours: z the approach, x the direction the jaws close along, the origin between the finger pads."""
    import torch
    root = Path(os.environ.get("RUA_GRASP_MODEL", Path.home() / "Projects" / "contact_graspnet_pytorch"))
    if not (root / "checkpoints" / "contact_graspnet" / "checkpoints" / "model.pt").exists():
        raise FileNotFoundError(f"no Contact-GraspNet at {root} (git clone https://github.com/elchun/contact_graspnet_pytorch there, or set RUA_GRASP_MODEL)")
    for p in (str(root), str(root / "Pointnet_Pointnet2_pytorch")):
        if p not in sys.path:
            sys.path.append(p)
    try:
        import pyrender  # noqa: F401
    except ImportError:   # only its training renderer imports it
        sys.modules["pyrender"] = types.ModuleType("pyrender")
    from contact_graspnet_pytorch import config_utils
    from contact_graspnet_pytorch.contact_grasp_estimator import GraspEstimator
    ck = root / "checkpoints" / "contact_graspnet"
    g = GraspEstimator(config_utils.load_config(str(ck), batch_size=1))
    try:
        # the checkpoint's pickle names only these besides tensors (checked with pickletools): data, not code
        with torch.serialization.safe_globals([(np._core.multiarray.scalar, "numpy.core.multiarray.scalar"), np.dtype, codecs.encode,
                                               type(np.dtype("float64")), type(np.dtype("int64"))]):
            g.model.load_state_dict(torch.load(ck / "checkpoints" / "model.pt", weights_only=True, map_location="cuda")["model"])
        g.model.eval()
        with torch.no_grad():
            grasps, scores, _, _ = g.predict_scene_grasps(np.asarray(pc_cam, np.float32), pc_segments={1: np.asarray(obj_pts, np.float32)},
                                                          local_regions=True, filter_grasps=True)
    finally:
        del g
        torch.cuda.empty_cache()
    G, s = np.asarray(grasps.get(1, np.zeros((0, 4, 4)))).reshape(-1, 4, 4), np.asarray(scores.get(1, [])).reshape(-1)
    G = G.copy()
    G[:, :3, 3] += PANDA_TCP * G[:, :3, 2]
    order = np.argsort(-s)[:top]
    return [(G[i], float(s[i])) for i in order]


def jaw_width(T_world_tcp, pts_world, pad=0.01, depth=0.03):
    """How wide the object is between the jaws of a grasp: the spread along the closing axis (x) of its points within the
    finger pads (|y| < pad) and along the fingers (from `depth` behind the tcp to 1 cm past it). None if no point is there."""
    p = (np.asarray(pts_world) - T_world_tcp[:3, 3]) @ T_world_tcp[:3, :3]
    m = (np.abs(p[:, 1]) < pad) & (p[:, 2] > -depth) & (p[:, 2] < 0.01)
    return float(np.ptp(p[m, 0])) if m.sum() >= 5 else None


if __name__ == "__main__":   # the width check: a 3 x 5 cm block, gripped across its 3 cm and along its 5 cm
    rng = np.random.default_rng(0)
    pts = np.c_[rng.uniform(-0.015, 0.015, 5000), rng.uniform(-0.025, 0.025, 5000), rng.uniform(0, 0.04, 5000)]
    T = np.eye(4)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])   # straight down, closing along world x
    T[2, 3] = 0.03
    assert abs(jaw_width(T, pts) - 0.03) < 0.002, jaw_width(T, pts)
    T[:3, :3] = np.array([[0, 1.0, 0], [1.0, 0, 0], [0, 0, -1.0]])   # closing along world y
    assert abs(jaw_width(T, pts) - 0.05) < 0.002, jaw_width(T, pts)
    print("ok")
