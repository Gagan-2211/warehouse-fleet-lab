#!/bin/bash
# Natural headless completion only: project-owned Gazebo master at this exact loopback URI.
# Pause is a transport lifecycle operation, NOT part of the simulated mission or score.
set -euo pipefail
[ "$GAZEBO_MASTER_URI" = http://127.0.0.1:11492 ]
[ "$#" = 1 ]; OUT=$1
# No accidental use against another instance: exact world, owned run path in actual process argv.
python3 -B - "$OUT" <<'PY2'
import pathlib,sys,os
out=pathlib.Path(sys.argv[1]).resolve();world=str(out/'run.world');mine=[]
for p in pathlib.Path('/proc').glob('[0-9]*/cmdline'):
 try:
  args=p.read_bytes().split(b'\0');uid=p.parent.stat().st_uid
  if uid==os.getuid() and args and pathlib.Path(os.fsdecode(args[0])).name=='gzserver' and os.fsencode(world) in args:mine.append(int(p.parent.name))
 except (OSError,ValueError):pass
assert len(mine)==1,('expected exactly one project-owned simulator',mine,world)
print('owned_gzserver',mine[0])
PY2
# Existing Gazebo Classic world control, bounded. No reset, stepping, time alteration or pose commands.
timeout 4 gz world -w warehouse -p 1
STATS=$(timeout 4 gz topic -w warehouse -e /gazebo/warehouse/world_stats -d 1)
printf '%s\n' "$STATS"
printf '%s\n' "$STATS" | grep -Eq '^paused: true$'
if printf '%s\n' "$STATS" | grep -Eq '^paused: false$'; then exit 1;fi
printf 'PAUSE_CONFIRMED\n'
