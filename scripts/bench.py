"""Pick-and-place benchmark in the practice world: random boxes, pick one, place it somewhere free.

  pixi run sim-elrobot && pixi run practice-elrobot --truth   (or any `rua serve --world sim --truth`)
  python scripts/bench.py --trials 10 --note "what changed"

Measures what the agent's skills achieve on their own: how far perceived boxes are from where they
really stand, how often pick_verified and place_verified succeed, how far the placed box ends up from
the target, and the time per trial. Appends one line to docs/benchmarks/results.jsonl with the commit.
"""
import argparse
import json
import subprocess
import time
from pathlib import Path

import numpy as np

from rua_agent import sdk as rh

COLOURS, SIZES = ["red", "green", "blue", "yellow"], [(0.03, 0.03, 0.03), (0.06, 0.03, 0.025), (0.035, 0.035, 0.035), (0.045, 0.03, 0.03)]


def spots(rng, n, gap=0.07):
    """n points within the arm's top-down reach, at least `gap` apart."""
    out = []
    while len(out) < n:
        p = np.array([rng.uniform(0.15, 0.23), rng.uniform(-0.13, 0.13)])
        if all(np.hypot(*(p - q)) >= gap for q in out):
            out.append(p)
    return out


def trial(ep, rng):
    pts = spots(rng, 4)
    k = rng.permutation(4)
    boxes = [{"id": f"b{i}", "color": COLOURS[k[i]], "size": SIZES[k[i]], "xy": pts[i].round(3).tolist(), "yaw_deg": float(rng.uniform(-80, 80))} for i in range(3)]
    if ep.observe()["held"]:
        ep.gripper("open")
        ep.detach()
    ep.home()
    ep.sim_setup(boxes)
    objs = ep.reperceive()
    seen = [min(np.hypot(*(np.array(o["obb"]["center"][:2]) - b["xy"])) for o in objs) if objs else 1.0 for b in boxes]
    r = {"seen_err_mm": round(1000 * float(np.mean(seen)), 1), "found": len(objs) == 3, "picked": False, "placed": False, "place_err_mm": None, "why": ""}
    t0 = time.time()
    try:
        o = min(objs, key=lambda o: np.hypot(*(np.array(o["obb"]["center"][:2]) - boxes[0]["xy"])))
        r["picked"] = bool(ep.pick_verified(o["id"])["ok"])
        if r["picked"]:
            ep.place_verified(pts[3].tolist())
            truth = next(b for b in ep.sim_truth() if b["id"] == "b0")
            r["place_err_mm"] = round(1000 * float(np.hypot(*(np.array(truth["xy"]) - pts[3]))), 1)
            r["placed"] = r["place_err_mm"] < 15 and not truth["held"]
        else:
            r["why"] = "pick failed"
    except Exception as e:  # a refusal is a failed trial, with its reason
        r["why"] = str(e)[:160]
    r["s"] = round(time.time() - t0, 1)
    return r


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--trials", type=int, default=10)
    a.add_argument("--seed", type=int, default=0)
    a.add_argument("--note", default="")
    a.add_argument("--commit", default="", help="the commit under test, when it is not this checkout's HEAD")
    a.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "docs" / "benchmarks" / "results.jsonl"))
    a = a.parse_args()
    ep, rng = rh.connect(), np.random.default_rng(a.seed)
    rs = []
    for i in range(a.trials):
        rs.append(trial(ep, rng))
        print(i, rs[-1], flush=True)
    ok = [r for r in rs if r["placed"]]
    row = {"when": time.strftime("%Y-%m-%d %H:%M"), "commit": a.commit or subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, cwd=Path(__file__).parent).stdout.strip(),
           "note": a.note, "trials": a.trials, "seed": a.seed, "found_all": sum(r["found"] for r in rs), "picked": sum(r["picked"] for r in rs), "placed": len(ok),
           "seen_err_mm": round(float(np.mean([r["seen_err_mm"] for r in rs])), 1), "place_err_mm": round(float(np.median([r["place_err_mm"] for r in ok])), 1) if ok else None,
           "s_per_trial": round(float(np.median([r["s"] for r in rs])), 1), "failures": [r["why"] for r in rs if not r["placed"]]}
    print(json.dumps(row, indent=1))
    with open(a.out, "a") as f:
        f.write(json.dumps(row) + "\n")
