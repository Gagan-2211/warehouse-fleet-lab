#!/usr/bin/env bash
# Plays one stage of the native plan, one run after another, and watches the temperature. Gagan has to have allowed native runs on this computer.
# usage: native_run.sh STAGE            stages: p8_pad p8_load p8_fleet p8_old p9_all (config/native_plan.txt) and bench (scripts/benchmark.py plan)
#        native_run.sh STAGE --list     only shows the runs
# Stops at the first run that does not pass; only in the stage bench a FAIL is a result like any other and the next run follows. A run that has a result is not played again.
# Exit code: 0 all passed, 1 a run did not pass, 3 too hot or no temperature reading. Limits: start below 75 degrees, stop at 85.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1; STAGE=$1; START=75; STOP=85; export PYTHONDONTWRITEBYTECODE=1
runs() { if [ "$STAGE" = bench ]; then python3 scripts/benchmark.py plan; else awk -F'|' -v s="$STAGE" '!/^#/ {gsub(/ /, "", $1); gsub(/ /, "", $2); if ($1 == s) {n = split($3, a, " "); for (i = 1; i <= n; i++) printf "--headless --scenario %s --seed %s --name %s/%s_%s\n", $2, a[i], s, $2, a[i]}}' config/native_plan.txt; fi; }
hot() { sort -n /sys/class/thermal/thermal_zone*/temp /sys/class/hwmon/hwmon*/temp*_input 2>/dev/null | awk '$1 > 5000 && $1 < 125000 {t = $1} END {if (t) print int(t/1000)}'; }      # the hottest sensor, whole degrees; empty: no reading
mapfile -t RUNS < <(runs); [ ${#RUNS[@]} -gt 0 ] || { sed -n '3,4p' "$0"; exit 2; }
[ "$2" = --list ] && { printf '%s\n' "${RUNS[@]}"; echo "${#RUNS[@]} runs"; exit; }
mkdir -p results/offline; NOTE=results/native_runs.log; PID=
end() { [ -n "$PID" ] && kill -INT "$PID" 2>/dev/null && wait "$PID"; }; trap 'end; exit 130' INT TERM      # launch.sh ends everything that it started, and nothing else
for a in "${RUNS[@]}"; do
  name=$(sed -n 's/.*--name \([^ ]*\).*/\1/p' <<< "$a"); log="results/offline/$(tr / _ <<< "$name").out"
  if [ -e "results/$name/result.json" ]; then grep -q '"result": "PASS"' "results/$name/result.json" && { echo "$name: PASS already"; continue; }; echo "$name: has a result that is not PASS"; [ "$STAGE" = bench ] && continue; exit 1; fi
  [ -e "results/$name" ] && { echo "results/$name was broken off. Keep it, move it to results/trials/, write down why, then start again"; exit 1; }
  for _ in $(seq 120); do T=$(hot); [ -n "$T" ] || { echo "no temperature reading: nothing is started"; exit 3; }; [ "$T" -lt $START ] && break; sleep 10; done
  [ "$T" -lt $START ] || { echo "still $T degrees after 20 minutes: nothing is started"; exit 3; }
  echo "$(date '+%F %T') start $name at $T degrees" | tee -a $NOTE; MAX=$T; FLEET_SIGNALS='' scripts/launch.sh $a > "$log" 2>&1 & PID=$!
  while kill -0 $PID 2>/dev/null; do
    T=$(hot); [ "${T:-0}" -gt "$MAX" ] && MAX=$T
    if [ -z "$T" ] || [ "$T" -ge $STOP ]; then echo "$(date '+%F %T') THERMAL STOP $name at ${T:-no reading}: no result" | tee -a $NOTE; end; exit 3; fi
    sleep 2; done
  wait $PID; CODE=$?; PID=; python3 scripts/test_stops.py after "$name" >> "$log" 2>&1; CLEAN=$?
  echo "$(date '+%F %T') end   $name exit $CODE, clean end: $([ $CLEAN = 0 ] && echo yes || echo NO), hottest $MAX degrees  $(grep -E '^(PASS|FAIL)' "$log" | head -1 | cut -c1-200)" | tee -a $NOTE
  if [ $CODE != 0 ] || [ $CLEAN != 0 ]; then [ "$STAGE" = bench ] && [ -e "results/$name/result.json" ] || { echo "stopped here. Keep results/$name, find the cause, never change a limit or a seed"; exit 1; }; fi
done
echo "stage $STAGE: all ${#RUNS[@]} runs have a result"
