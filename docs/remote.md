# Driving the cell from your own laptop

The cell's machine runs `rua gate`: one teammate at a time gets the cell for a turn (5 minutes unless an admin
changes it). Everything else is what the operator's own agent uses: the kernel, `rua py`, the SDK (`ep`, `cell`).

## On the cell's machine (the operator)

```bash
pixi run rua serve --cell        # the harness, as always (stays on 127.0.0.1)
pixi run rua gate --host 192.168.1.20   # the wifi address only (default 0.0.0.0: every network); port 6030
                                 # first start writes ~/.rua/remote/users.yaml (mode 600)
```

Add each teammate to `~/.rua/remote/users.yaml` (`python -c "import secrets; print(secrets.token_hex(16))"` for a
token), restart the gate, and give them their name, token and the machine's IP:

```yaml
operator: {token: 3f...e1, role: admin}
alice:    {token: 9a...07, role: member}
```

The operator's own kernel and Claude Code session on this machine are not gated: they talk to the server directly.

## On your laptop

```bash
git clone <this repo> && cd rua
python3 -m venv .venv && . .venv/bin/activate                # Ubuntu's own pip refuses installs outside a venv
pip install numpy pyyaml && pip install -e src/rua_agent     # only the client: no ROS needed
export RUA_HOST=192.168.1.20:6030 RUA_TOKEN=alice:9a...07
rua remote status                # who holds the cell, how long is left
rua remote take                  # your turn starts now
rua kernel &                     # your own kernel; it reaches the cell through the gate (a second one on the same laptop: RUA_KERNEL_PORT=6023)
rua py 'print(cell.describe())'
rua py 'show(cell.orange.view())'   # pictures come back to ~/.rua/images on your laptop
rua stop                         # always works, turn or not
rua remote release               # done early: the next one can go
```

Without a turn, only `stop`, `observe` and `describe` pass. When your turn runs out the gate stops the arm and refuses
your calls; you can take it again after one more turn's length (others first). Calibration calls are for admins.

**Admins:** `rua remote extend 120` / `rua remote extend -60` (the current turn), `rua remote limit 600` (the next
turns), `rua remote revoke` (ends it now and stops the arm).

## Pointing your agent at it

Give Claude Code (or any coding agent that can run shell commands) the operator's `agent/CLAUDE.md` as its
instructions, with the two variables set in its shell. It drives the cell exactly as the operator's agent does:
`rua py '<code>'` cells, with `cell` (or `ep`) preloaded. Tell it to run `rua remote take` first and to watch
`rua remote status` for the time left.

**Security.** Plain TCP on the team wifi: the token is never sent (a challenge proves it both ways), but the traffic
is not encrypted. Requests carry only plain data and numpy arrays. Anyone with a token and a turn can move the arms:
hand tokens out as you would the arm. Off the LAN: an ssh tunnel (`ssh -L 6030:localhost:6030 cell-machine`).
