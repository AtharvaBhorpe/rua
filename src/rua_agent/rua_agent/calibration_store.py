"""Where calibration results are kept: the one module that knows their files and format.

  load()             {name: result} kept so far
  save(name, data)   keep one result (a dict, numpy arrays allowed); the file written, or None
  drop(name)         forget one

Names: scene_camera, overhead_camera, wrist_camera, robot, table, depth_bias, table_tags.
Two adapters, chosen by the world (world.py): `Files` for the real world, one JSON file per result in
<workdir>/calib/<robot>/ (the format the arm's saved calibration is in: keep it byte for byte), and
`Memory` for the practice world, which hands over its own imperfect calibration, so it starts empty and
what calibration finds there lasts the run.
"""

import json
import time

import numpy as np


class Files:
    def __init__(self, dir):
        self.dir = dir

    def load(self):
        got = {f.stem: json.loads(f.read_text()) for f in self.dir.glob("*.json")}
        print(f"calibration from {self.dir}: {sorted(got) or 'none yet (no perception until calibrate_scene has run)'}", flush=True)
        return got

    def save(self, name, data):
        self.dir.mkdir(parents=True, exist_ok=True)
        f = self.dir / f"{name}.json"
        f.write_text(json.dumps({**data, "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=1,
                                default=lambda v: v.tolist() if isinstance(v, np.ndarray) else v.item()))
        return str(f)

    def drop(self, name):
        (self.dir / f"{name}.json").unlink(missing_ok=True)


class Memory:
    def __init__(self):
        self.results = {}

    def load(self):
        return dict(self.results)

    def save(self, name, data):
        self.results[name] = data

    def drop(self, name):
        self.results.pop(name, None)
