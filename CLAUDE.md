# Working on rua

- Write code with the ponytail skill at level **ultra**, always (`.claude/skills/ponytail/`, vendored from
  github.com/dietrichgebert/ponytail, MIT): the smallest change that fully solves the task, and question any
  part of a request the need does not justify before building it.
- `agent/CLAUDE.md` is for the agent that drives the robot, not for development.
- Tests: `python -m pytest src/rua_agent/test` with the mock stack and `rua serve --robot elrobot --world sim --truth` running.
