#!/usr/bin/env bash
# Builds src/ into install/ (Release), runs the self-test of the controllers and stores the routes, so that no robot has to plan them at start-up. New in Phase 7: also the packages of the docking lab (src/wdl_*, need OpenCV and Eigen).
# Their unit tests: colcon --log-base logs/colcon test --base-paths src --merge-install --packages-select wdl_core wdl_perception
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"; cd "$FLEET" || exit 1
colcon --log-base logs/colcon build --base-paths src --merge-install --event-handlers console_direct- console_cohesion+ --cmake-args -DCMAKE_BUILD_TYPE=Release > logs/build.log 2>&1 || { grep -E 'error|Error' -A3 logs/build.log | head -40; exit 1; }
grep -c warning: logs/build.log | sed 's/$/ compiler warnings/'; install/lib/fleet_control/bench check config/controllers.yaml && python3 scripts/routes.py
