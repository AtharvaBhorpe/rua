# Glossary

- **Arm model** (`rua_agent/arm.py`): the one module that answers "where is the tool" (`pose`) and
  "which joint angles put it there" (`reach`). It applies the joint offsets; nothing else does.
- **Encoder angles**: the joint angles the servos report and a trajectory commands. Joint goals,
  named poses, joint limits and MoveIt's collision checks are in encoder angles.
- **Joint offsets**: what `calibrate_scene` solves for each joint's zero, in radians. True angle =
  encoder angle + offset.
- **True pose**: where a link really is, from the true angles. Every tool pose the harness takes,
  reports or draws is a true pose.
- **Scene model** (`rua_agent/scene_model.py`): what the harness believes is on the table, the
  object in the jaws and what MoveIt has been sent. It answers what MoveIt's copy lacks
  (`changes()`); the harness sends that.
- **World** (`rua_agent/world.py`): what differs between the real setup and the practice world
  (where the jaws stop, whether calibration is kept in files and what it looks for, how long the arm
  settles, keeping the practice arm in step). Two adapters: `RealWorld` and `SimWorld`, the
  **practice world** (boxes, a rendered camera, jaws that hold, and a ground truth).
