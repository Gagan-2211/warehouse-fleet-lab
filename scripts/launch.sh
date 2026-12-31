#!/usr/bin/env bash
# The fleet: opens Gazebo, lets tasks arrive, robots bid for them, drive, hand work over, help each other and tow a broken one to repair. Prints the scored result and keeps the window open.
# Close the window or press Ctrl-C to stop everything.
# Options: --scenario NAME   shift (default, everything at once), drain_recovers, drain_kinds, demo (Phase 5), handover, helper, tile, breakdown, breakdown_middle, breakdown_aisle, .., docking_one, docking_fleet, .. (Phase 7), integration_day, _traffic, _faults, .. and freight_N (Phase 9), load_store, load_chain, load_fleet, .. (Phase 8, real loads), or a random stream such as light_1, congested_2, mixed_3 (config/scenarios.yaml)
#          --policy NAME     cost (default) or nearest: how the hub picks the winner           --headless   no window, exit when done
#          --speed FACTOR  simulation wall-time pacing only; existing make_run.py option, unchanged physics step/solver
#          --film            also record a video                                              --dashboard  also show the live dashboard at http://127.0.0.1:8090, every auction in detail at /auctions
#          --name DIR        results folder below results/ (default demo/<time>)               --seed N     Gazebo's random seed (lidar noise)
# Started in the background by a script, this shell and everything below it would ignore the stop signal; the simulator would have to be killed, which ruins the film
[ -n "$FLEET_SIGNALS" ] || FLEET_SIGNALS=1 exec env --default-signal=INT,QUIT "$0" "$@"
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"; cd "$FLEET" || exit 1
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-disabled:}"      # with no desktop bus around, the window would start one that outlives the demo
SCENARIO=shift; POLICY=cost; GUI=1; FILM=; BOARD=; NAME="demo/$(date +%Y%m%d_%H%M%S)"; SEED=1; EXTRA=(); ARGS=("$@")
while [ $# -gt 0 ]; do case "$1" in
  --scenario) SCENARIO=$2; shift;; --policy) POLICY=$2; shift;; --speed) EXTRA+=(--speed "$2"); shift;; --headless) GUI=;; --film) FILM=1; EXTRA+=(--film 1280x720x15);; --dashboard) BOARD=1;; --name) NAME=$2; shift;; --seed) SEED=$2; shift;;
  *) sed -n '2,7p' "$0"; exit 2;; esac; shift; done
sim_running && { echo "another Gazebo is running; close it first"; exit 4; }
rm -f /dev/shm/{,sem.}fastrtps_port{304??,305??,306[0-4]?}{,_el,_mutex}               # message ports of this ROS domain (92: 30400 to 30649) left by a run that was killed; such a port can keep one robot from ever hearing its first request
shm() { find /dev/shm -maxdepth 1 -user "$(id -un)" \( -name 'fastrtps_*' -o -name 'sem.fastrtps_*' \) | sort; }; SHM_BEFORE=$(shm)      # shared memory that was there before this run is left alone
OUT="$FLEET/results/$NAME"; [ -e "$OUT/truth.csv" ] && { echo "$OUT already holds a run; choose another --name"; exit 5; }
[ -z "$FILM" ] || [ plugins/libfilm.so -nt plugins/film.cpp ] || g++ -O2 -shared -fPIC -o plugins/libfilm.so plugins/film.cpp $(pkg-config --cflags --libs gazebo OGRE OGRE-Terrain OGRE-Paging) || exit 1      # the film camera, built once
[ -x install/lib/fleet_control/container ] || scripts/build.sh || exit 1      # the four controllers and the container of Nav2 parts, built once
source install/setup.bash; mkdir -p "$OUT"
read -r R BOX < <(python3 scripts/scenarios.py "$SCENARIO" "$OUT" "$POLICY"); [ -n "$R" ] || { echo "no scenario $SCENARIO"; exit 2; }; [ -n "$BOX" ] && EXTRA+=(--box "$BOX")
python3 scripts/make_run.py "$OUT" "$R" "${EXTRA[@]}" || exit 1
echo "$(date '+%F %T')  $NAME  scenario=$SCENARIO policy=$POLICY robots=$R seed=$SEED ${EXTRA[*]}" >> results/runs.log
set -m                                   # every background job gets its own process group, so stop() reaches all of it and nothing else
JOBS=()
stop() {
  trap - EXIT; trap '' INT TERM; echo "stopping, takes up to 15 s"
  for p in "${JOBS[@]}"; do kill -INT "$p" 2>/dev/null; done                      # the parent passes it on; a second signal would cut its children short
  for _ in $(seq 40); do for p in "${JOBS[@]}"; do kill -0 -- "-$p" 2>/dev/null && { sleep .5; continue 2; }; done; break; done
  for p in "${JOBS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; wait 2>/dev/null
  comm -13 <(echo "$SHM_BEFORE") <(shm) | xargs -r rm -f                          # what this run's processes, all ended now, left in shared memory
}
trap stop EXIT; trap 'exit 130' INT TERM
python3 scripts/record.py "$OUT" "$R" > "$OUT/record.log" 2>&1 & REC=$!; JOBS+=($REC)
ros2 launch launch/fleet.launch.py run:="$OUT" seed:="$SEED" sigterm_timeout:=15 > "$OUT/launch.log" 2>&1 & JOBS+=($!)
[ -n "$FILM" ] && { python3 scripts/film.py "$OUT" "$R" > "$OUT/film.log" 2>&1 & CAM=$!; JOBS+=($CAM); }
[ -n "$BOARD" ] && { python3 scripts/dashboard.py "$OUT" > "$OUT/dashboard.log" 2>&1 & JOBS+=($!); echo "live dashboard: http://127.0.0.1:8090   auctions in detail: http://127.0.0.1:8090/auctions"; }
[ -n "$GUI" ] && { nice -n 5 gzclient --verbose > "$OUT/window.log" 2>&1 & WIN=$!; JOBS+=($WIN); }
for k in ${R//,/ }; do python3 scripts/agent.py "$OUT" "$k" >> "$OUT/agents.log" 2>&1 & JOBS+=($!); done      # one process per robot: each decides for itself
echo "scenario $SCENARIO, winner by $POLICY, robots $R, results in $OUT"
python3 scripts/hub.py "$OUT" & T=$!; JOBS+=($T)
up() { grep -q READY "$OUT/events.jsonl" 2>/dev/null; }
while kill -0 $T 2>/dev/null; do
  [ -n "$GUI" ] && ! kill -0 $WIN 2>/dev/null && { echo "window closed, stopping"; exit 0; }
  [ $SECONDS -lt 100 ] && ! up && grep -q '_container/load_node (timeout)' "$OUT/launch.log" && break      # ROS lost the answer to "load the navigation of this robot": it will never come up
  sleep .3; done
if ! up; then                                                                   # start again, at most twice; the attempt is no result and is kept in results/trials/
  grep -m5 -E 'ERROR|died|exception|Error|load_node .timeout' "$OUT/launch.log" "$OUT/agents.log" | cut -c1-300
  if [ "${FLEET_TRY:=1}" -lt 3 ]; then
    stop; mkdir -p results/trials; mv "$OUT" "results/trials/$(tr / _ <<< "$NAME")_start$FLEET_TRY"; echo "not all robots came up, starting again (attempt $((FLEET_TRY+1)) of 3)"
    exec env -u FLEET_SIGNALS --default-signal=INT,QUIT,TERM FLEET_TRY=$((FLEET_TRY+1)) "$FLEET/scripts/launch.sh" "${ARGS[@]}"
  fi
fi
wait $T
kill -INT $REC; wait $REC 2>/dev/null
[ -n "$FILM" ] && { kill -INT $CAM; wait $CAM; cat "$OUT/film.log" "$OUT/film_encoder.log"; }
python3 scripts/score.py "$OUT"; CODE=$?
echo "$(date '+%F %T')  $NAME  finished, exit code $CODE  $(python3 -c "import json,sys; r=json.load(open(sys.argv[1])); print(r['result'], r['why'])" "$OUT/result.json" 2>/dev/null)" >> results/runs.log
# Clear active update loop only after sealed ALL HOME, or sealed terminal FAULT with independently proven actual stationary last second; preserve genuine FAIL and nonzero exit.
# GUI demos and fault/interrupt stop semantics are unchanged. Retain the original 15s SIGINT deadline.
if [ -z "$GUI" ] && [ -s "$OUT/result.json" ] && python3 -B scripts/quiesce_navigation.py --seal-only "$OUT" > "$OUT/shutdown_terminal.log" 2>&1
then
  if ! scripts/pause_finished_world.sh "$OUT" > "$OUT/shutdown_pause.log" 2>&1; then
    echo 'Verified natural-end physics pause failed; cleaning up without relaxing deadline'; CODE=1
  elif ! timeout 10 python3 -B scripts/quiesce_navigation.py "$OUT" > "$OUT/shutdown_lifecycle.log" 2>&1; then
    echo 'Verified Nav2 natural-end lifecycle shutdown failed; cleaning up without relaxing deadline'; CODE=1
  fi
fi
[ -n "$GUI" ] && { echo "finished; close the Gazebo window or press Ctrl-C to quit"; wait $WIN; }
exit $CODE
