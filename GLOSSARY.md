# Glossary

- **Arm model** (`rua_agent/arm.py`): the one module that answers "where is the tool" (`pose`) and
  "which joint angles put it there" (`reach`). It applies the joint offsets; nothing else does.
- **Cell**: the table with every arm, camera and object on it, described in one frame. What the
  agent is given a task in.
- **Workspace**: the box one arm's tool point must stay inside. Each arm has its own; the cell is
  not a workspace.
- **Handover zone**: a patch of table that two arms can both reach, where one puts an object down
  for the other.
- **Visible area**: the part of the table the perceiving cameras see. An object outside it is not
  found, so the agent takes and places objects only inside it. Not a workspace: that is one arm's.
- **Encoder angles**: the joint angles the servos report and a trajectory commands. Joint goals,
  named poses, joint limits and MoveIt's collision checks are in encoder angles.
- **Joint offsets**: what `calibrate_scene` solves for each joint's zero, in radians. True angle =
  encoder angle + offset.
- **True pose**: where a link really is, from the true angles. Every tool pose the harness takes,
  reports or draws is a true pose.
- **Scene model** (`rua_agent/scene_model.py`): what the harness believes is on the table, the
  object in the jaws and what MoveIt has been sent. It answers what MoveIt's copy lacks
  (`changes()`); the harness sends that.
- **Calibration store** (`rua_agent/calibration_store.py`): where calibration results are kept
  (`load`, `save`, `drop`), the one module that knows their files and format. Two adapters: `Files`
  for the real world (`<workdir>/calib/<robot>/<name>.json`) and `Memory` for the practice world.
- **World** (`rua_agent/world.py`): what differs between the real setup and the practice world
  (where the jaws stop, where calibration is kept and what it looks for, whether the table's height
  is known or measured, how long the arm settles, keeping the practice arm in step). Two adapters: `RealWorld` and `SimWorld`, the
  **practice world** (boxes, a rendered camera, jaws that hold, and a ground truth).
