#!/usr/bin/env bash
# Checks geometry, IDs, clearances, grid reachability and the directed lane network. No simulator, no robot.
source "$(dirname "$0")/env.sh"; exec python3 "$FLEET_ROOT/scripts/validate.py"
