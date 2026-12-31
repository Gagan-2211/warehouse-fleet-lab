#!/usr/bin/env bash
# Regenerates world, meshes, map, stations, route graph and floor plan from config/layout.yaml.
source "$(dirname "$0")/env.sh"; exec python3 "$FLEET_ROOT/scripts/build_world.py"
