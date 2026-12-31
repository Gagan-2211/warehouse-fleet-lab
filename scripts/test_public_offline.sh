#!/usr/bin/env bash
# Bounded public smoke checks only. No ROS, Gazebo, native build or private historical baseline.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
OUT=results/public-smoke
mkdir -p "$OUT"
export MPLCONFIGDIR="$OUT/mpl"
python3 -B -c 'import numpy, scipy, cv2, yaml, PIL; print("Python point-model dependencies available")' || exit 2
tests=(battery_load hub_messages audit_selftest score_selftest metrics_selftest fork_geometry payload_rules benchmark_selftest board)
cmds=('scripts/test_load.py' 'scripts/test_rules.py' 'scripts/audit.py --selftest' 'scripts/score.py --selftest' 'scripts/metrics.py --selftest' 'scripts/check_handling.py' 'scripts/test_payload.py --rules' 'scripts/benchmark.py --selftest' 'scripts/test_board.py')
failed=0
printf 'test\tstatus\n' > "$OUT/summary.tsv"
for i in "${!tests[@]}"; do
  n="${tests[$i]}"
  if timeout 60s python3 -B ${cmds[$i]} > "$OUT/$n.log" 2>&1; then
    printf '%s\tPASS\n' "$n" | tee -a "$OUT/summary.tsv"
  else
    printf '%s\tFAIL\n' "$n" | tee -a "$OUT/summary.tsv"
    failed=1
  fi
done
exit "$failed"
