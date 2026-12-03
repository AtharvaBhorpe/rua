#!/usr/bin/env bash
# Record the screen while the Rerun window (pixi run view) is on it, for the timeline docs and the presentation.
#   scripts/record_view.sh start [label]    -> recordings/<time>-<label>.mp4 (not in git)
#   scripts/record_view.sh stop
# Records the whole monitor the window is on, so it refuses when the window's workspace is not the one showing.
set -euo pipefail
dir="$(cd "$(dirname "$0")/.." && pwd)/recordings"; pidfile="$dir/.pid"
case "${1:-}" in
  start)
    read -r mon ws < <(hyprctl clients -j | python3 -c 'import json,sys; c=[c for c in json.load(sys.stdin) if c["class"]=="rerun"]; print(c[0]["monitor"], c[0]["workspace"]["id"]) if c else print("- -")')
    [ "$mon" != "-" ] || { echo "no Rerun window: start it with 'pixi run view'"; exit 1; }
    name=$(hyprctl monitors -j | python3 -c "import json,sys; m=[m for m in json.load(sys.stdin) if m['id']==$mon and m['activeWorkspace']['id']==$ws]; print(m[0]['name'] if m else '')")
    [ -n "$name" ] || { echo "the Rerun window is on workspace $ws, which is not showing: bring it up first"; exit 1; }
    mkdir -p "$dir"; out="$dir/$(date +%Y%m%d-%H%M%S)-${2:-run}.mp4"
    setsid gpu-screen-recorder -w "$name" -f 30 -o "$out" >/dev/null 2>&1 & echo $! > "$pidfile"
    echo "recording $name to $out" ;;
  stop)
    [ -f "$pidfile" ] && kill -INT "$(cat "$pidfile")" 2>/dev/null && rm -f "$pidfile" && echo "stopped; see $dir" || echo "nothing is recording" ;;
  *) echo "usage: $0 start [label] | stop"; exit 1 ;;
esac
