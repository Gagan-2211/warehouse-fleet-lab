#!/usr/bin/env bash
# Opens Gazebo's own window on a run that is going on without one, saves one picture of that window and closes it again. usage: window_shot.sh OUT.png
OUT=$(realpath -m "$1"); source "$(dirname "${BASH_SOURCE[0]}")/env.sh"; cd "$FLEET" || exit 1; sim_running || { echo "no simulation is running"; exit 1; }
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-disabled:}"; set -m
nice -n 5 gzclient > logs/window_shot.log 2>&1 & W=$!; trap 'kill -INT -- -$W 2>/dev/null; for _ in $(seq 20); do kill -0 -- -$W 2>/dev/null || exit; sleep .5; done; kill -KILL -- -$W' EXIT
for _ in $(seq 60); do ID=$(PYTHONPATH=scripts python3 -c "import check_launcher as c; print(c.window() or '')"); [ -n "$ID" ] && break; sleep .5; done; [ -n "$ID" ] || { echo "no window"; exit 1; }
sleep 8; gst-launch-1.0 -q ximagesrc xid="$ID" num-buffers=1 ! videoconvert ! pngenc ! filesink location="$OUT" && echo "saved $OUT"
