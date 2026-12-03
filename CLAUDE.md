# Working on rua

- Write code with the ponytail skill at level **ultra**, always (`.claude/skills/ponytail/`, vendored from
  github.com/dietrichgebert/ponytail, MIT): the smallest change that fully solves the task, and question any
  part of a request the need does not justify before building it.
- `agent/CLAUDE.md` is for the agent that drives the robot, not for development.
- Tests: `python -m pytest src/rua_agent/test` with the mock stack and `rua serve --robot elrobot --world sim --truth` running. Without the stack only the offline tests run; the rest are skipped.

## The hackathon record

This is a hackathon build, and `docs/` is the material for the final presentation. Keep it current
as part of the work, not afterwards.

- **After every feature, fix or real-arm session, update `docs/timeline.md`:** what changed; what
  went wrong, its cause and the correction; each decision with the alternatives considered and why
  it was chosen; the measurement that shows its effect; what was not tested. A new feature also
  gets a section in `docs/how-it-works.md` (the problem, the idea from first principles, where the
  code is).
- **Benchmark often.** With the practice world running, `python scripts/bench.py --note "<what
  changed>"` before and after any change to perception, planning or the skills. It appends to
  `docs/benchmarks/results.jsonl`; put the comparison in `docs/benchmarks.md`. Real-arm
  measurements (calibration fit, hover test, pick trials) go in the same file with the date.
- **Pictures in everything.** Save them to `docs/images/` as JPEG, at most 1280 wide: `ep.annotate`
  pictures, Rerun screenshots (`scripts/rerun_mcp.py call viewer_save_screenshot ...`), camera
  frames, photos of the setup. Photos with people in them are fine: the user says which to take out.
- **Record the Rerun window.** Before a real-arm run, a benchmark or a demo, run
  `scripts/record_view.sh start <label>` and `stop` afterwards (it records the monitor the window is
  on into `recordings/`, which is not in git). If it says the window is not showing, ask the user to
  bring it up or to start their own screen recording, and do not carry on silently without one.
  Name the clip in the timeline entry.

## With the real arm powered

- Take a camera picture and look at it before any motion: no person within reach.
- Run test stacks on their own ROS domain and port, in their own process group, and stop them by
  group or PID. Never `pkill -f` a pattern: the real launch can match it.
- A joint goal, a calibration or a benchmark on the real arm only when the user asked for that run.
