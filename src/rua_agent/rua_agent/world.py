"""The world the harness acts in, behind one seam: what differs between the real setup and the practice world.

  settle_s                 seconds the arm needs to come to rest after a move, before a calibration picture
  calibration_store(dir)   where calibration results are kept (calibration_store.py): files in `dir`, or memory
  table_z                  the table's height when the world knows it, or None: then calibration measures it
  follow(outline)          keep the world's arm in step with the arm now; outline(offsets) -> (tool pose, capsules)
  jaws(pct)                where the jaws will stop, in percent open, when `pct` is asked for
  calibration_targets(c)   what calibration looks for, given the robot config's `calibration` section
  practice(), truth()      the practice world itself and its ground truth, for sim_setup and sim_truth: the real world refuses

Two adapters: RealWorld here (the servo decides where the jaws stop, files keep the calibration; also a server
started without a practice world), and the practice world, SimWorld in simworld.py. The cameras sit behind their own
seam (cameras.py): the practice world is also one camera source.
"""

from . import calibration_store
from .rpc import HarnessError


class RealWorld:
    settle_s = 0.5
    table_z = None  # where calibration measures it

    def follow(self, outline):
        pass  # the real arm is where it is

    def jaws(self, pct):
        return pct  # the servo stops on what is between the jaws: the gripper call reads where afterwards

    def calibration_targets(self, c):
        return c

    def calibration_store(self, dir):
        return calibration_store.Files(dir)

    def practice(self):
        raise HarnessError("there is no practice world: the server was not started with --world sim")

    def truth(self):
        raise HarnessError("ground truth is not available to the agent")
