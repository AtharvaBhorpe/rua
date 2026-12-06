# The web page, voice and the lidar: a guide for the team

The cell's laptop serves a page that shows the three arms live, the cameras, and takes tasks typed or spoken.
A task is done by a headless Claude agent on the laptop, and **nothing moves until the operator presses Run**.
How it works: [how-it-works.md](how-it-works.md) ("The web UI", "The lidar proximity sensor"). To drive the cell
from your own machine with the SDK or CLI instead: [remote.md](remote.md).

## Set up once (on the machine that runs the harness)

```bash
git pull && pixi install
cd web && npm ci --ignore-scripts && npm run build && cd ..      # the page; web/dist is not in git
pixi run bash -c 'colcon build --symlink-install --base-paths src --packages-select rua_agent'
```

Typed and spoken tasks need the `claude` CLI installed and signed in on that machine.

## Run

```bash
pixi run bash -c "source install/setup.bash && ros2 run rua_agent rua serve --cell $PWD/config/cell/cell.yaml --world ros"
```

Open <http://127.0.0.1:8765>. `--no-web` leaves the page out; `RUA_WEB_PORT` moves it. With `--world sim` the
badge reads SIM, otherwise REAL.

The page listens on the laptop only. From another machine, tunnel it (the microphone also needs `localhost`):

```bash
ssh -L 8765:127.0.0.1:8765 <user>@<laptop-ip>      # then open http://127.0.0.1:8765 on your machine
```

Everyone with the page can move the arms. One operator at a time; agree who.

## Using the page

| What | How |
| --- | --- |
| A task | Type it ("make orange pick the blue cube"), Enter, then **Run** or **Drop** in the panel. One task at a time. |
| A question | The same way ("which arm holds something?"); the agent looks and answers without moving. |
| Stop | The red **STOP** or Esc: ends the agent first, then stops the arms. |
| Manual | Pick an arm (orange / black / so101), tab *Manual*: Home, Rest, Open, Close, jog a joint. These move the real arm **at once, with no Run panel**. Torque and gestures do nothing. |
| Cameras | The panel top right; *Objects* draws the boxes the harness sees. |

The agent's rules are in `web_ui.py` (`AGENT_RULES`): a camera picture before any motion, speed at most 0.2,
only the orange and the SO-101 (the black's calibration is 12 mm off: recalibrate before using it).

## Voice (ElevenLabs)

1. Make an agent at elevenlabs.io (Conversational AI). Give it a client tool `propose_task` with one string
   parameter `description`, "wait for response" on. Public agent: no key needed.
2. On the harness machine, `~/.rua/voice.json` (yours, never in git):
   `{"agent_id": "<id>", "mode": "public"}`, or for a private agent `{"agent_id": "<id>", "api_key": "<key>"}`.
   The environment variables `ELEVENLABS_AGENT_ID` / `ELEVENLABS_API_KEY` do the same.
3. Restart `rua serve`. Hold **space** (or the button) while you speak, or switch **hands-free** on.

What you say appears in the Run / Drop panel; when the robot finishes, the voice says the result. The page tells
the agent what the cell is at the start of each session (`CONTEXT` in `web/src/voice/elevenlabs.ts`); the greeting
is the agent's own first message, set in the ElevenLabs dashboard.

Known limits: anything heard of three words or more is offered as a task, chatter too (Drop it). The spoken path
was tested with a fake microphone only.

## The lidar (RPLIDAR C1)

The harness carries github.com/ramazanpidesi1416/lidar-proximity-alert-system: the same detection (new returns against
a recorded background), the same three zones, the same sounds, and only the front half of the lidar counts (the
table side, from `calibration_center_2point.json`). On top of the alarm it acts on the arms:

| Zone | From the lidar | Arms | Sound |
| --- | --- | --- | --- |
| FAR | 48 to 60 cm | speed ×0.65 | Kazoo Kid |
| NEAR | 30 to 48 cm | speed ×0.35 | Gandalf |
| CRITICAL | up to 30 cm | stop, new motions refused | Andreas |

A sound plays when the zone changes and again after each clip; it stops when the zone is clear. The clips are not in
git: copy the repo's `sounds/*.wav` to `~/.rua/lidar_sounds/` (without them a synthesized horn plays). Settings in
`src/rua_agent/config/elrobot.yaml` under `lidar:` (`backend`, `sound`, `muted`, `front_only`).
The page has a "Lidar sound on/off" switch in its top bar; it silences only, the slowing and the stop stay.

```bash
pixi run python scripts/lidar_view.py              # the scan, the background and the zones in a window; M mutes
# after the lidar or the furniture moved: nobody near, then
pixi run python scripts/lidar_background.py        # 8 s of scans -> config/lidar/background.npz (keeps a backup)
pixi run rua py 'print(cell.lidar())'              # what the harness reads
```

Only one program reads the lidar: close the window before starting `rua serve`. If the lidar fails it does not
block the arms (the error is in `lidar()`): it is a help, not a safety system.

## When something is wrong

| You see | Do |
| --- | --- |
| A blank page or 404 | `web/dist` is missing: build the page (above). |
| "waiting for rua serve" | The harness is not up yet (about a minute), or it stopped: look at its terminal. |
| The task answers "kernel" errors | Type the task again; the agent runs `./rua reset` once by itself. |
| Voice: "not configured" | `~/.rua/voice.json` is missing or has no `agent_id`; restart `rua serve` after writing it. |
| No sound, no microphone | Click the page once; allow the microphone; use `localhost`, not the laptop's IP. |
| Boxes beside the objects in a camera | That camera was moved: `relocalize_camera("scene")` for each arm that uses it (no motion). |
