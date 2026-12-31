#!/usr/bin/env python3
"""Can the lab's pose estimator find the tote from where this robot carries its camera? The lab's camera stood 0.99 m high, this one 0.79 m (config/docking.yaml).
Draws depth pictures of the pad by ray casting (tote, pallet, the crates around it, floor), with the lab's sensor noise, and gives them to the estimator's own command line program. No simulator, no ROS running; needs scripts/build.sh first.
usage: test_camera.py [PICTURES per distance, default 20]     writes results/offline/camera.json
Phase 8: the same again with the rail frame behind the tote, with and without a load on it, at both docking stations with rails.
Limits, written on 28 December 2026 before the first run: at every distance at least 90 % of the pictures give a pose, those are at most 0.03 m and 3 degrees off, and none is more than 0.05 m off."""
import json
import math
import os
import subprocess
import sys
import tempfile

import numpy as np

from make_run import DOCK, PALLET, ROOT, optical, pad, stand_parts, V  # make_run sets the world/scripts import path
from payload import PAY, PLACES, REACH
from routes import G

CAM = DOCK['camera']; W, H = CAM['width'], CAM['height']; F = W/2/math.tan(CAM['hfov']/2); SHARE, NEAR, TURN, NEVER = .9, .03, 3.0, .05


def frame(x, y, z, a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1.0]])


def mount():
    """Camera in the robot's frame, the axes of a picture."""
    x, y, z, w = optical(CAM['pitch']); T = np.eye(4); T[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)], [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)], [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]; T[:3, 3] = CAM['x'], 0, CAM['z']; return T


def picture(cam, boxes):
    """Distance along the optical axis of the nearest surface in every pixel. boxes: (frame, size)."""
    v, u = np.mgrid[0:H, 0:W]; rays = np.stack([(u-W/2+.5)/F, (v-H/2+.5)/F, np.ones_like(u, float)], -1).reshape(-1, 3)@cam[:3, :3].T; o = cam[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        best = np.where(rays[:, 2] < 0, -o[2]/rays[:, 2], np.inf)                # the floor
        for T, size in boxes:
            p, d = (o-T[:3, 3])@T[:3, :3], rays@T[:3, :3]; a, b = (-np.array(size)/2-p)/d, (np.array(size)/2-p)/d; near, far = np.minimum(a, b).max(1), np.maximum(a, b).min(1); best = np.where((near < far) & (near > 0), np.minimum(best, near), best)
    return np.where(best < CAM['far'], best, np.nan).astype(np.float32).reshape(H, W)


def behind(p, load):
    """The rail frame of a place, and a load on its rails."""
    x, y, w = G[pad(p)]['work']; here = frame(x, y, 0, math.radians(w)); a, b, h = PAY['load']['size']; parts = [q for d in stand_parts(p) for q in d.values()]+[[REACH, 0, PAY['deck']['top']+h/2, a, b, h]]*load; return [(here@frame(*q[:3], 0), q[3:]) for q in parts]


def main(n):
    rows = look(n, next(iter(DOCK['stations'])), None)
    for p in [p for p in PLACES if p in DOCK['stations']]:
        rows += look(n, p, False)+look(n, p, True)
    bad = [r for r in rows if not r['ok'] or r['wrong_pose']]; os.makedirs(ROOT+'/results/offline', exist_ok=True); json.dump({'result': 'FAIL' if bad else 'PASS', 'limits': {'share': SHARE, 'm': NEAR, 'deg': TURN, 'never_m': NEVER}, 'camera': CAM, 'rows': rows}, open(ROOT+'/results/offline/camera.json', 'w'), indent=1); print('camera height:', 'FAIL' if bad else 'PASS'); return bool(bad)


def look(n, name, rails):
    """rails: None = no frame behind the tote, as in Phase 7; else whether a load stands on it."""
    tool = ROOT+'/install/lib/wdl_perception/tote_pose_cli'; rng = np.random.default_rng(1); M = mount(); rows = []; station = DOCK['stations'][name]; tx, ty, ta = station['tote']
    around = [b for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if b[0] not in ('FLOOR', station['load']) and math.dist(b[1:3], (tx, ty)) < 6+max(b[4:6])]; pallet = next(b for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if b[0] == station['load']); fixed = [(frame(b[1], b[2], (b[6]+b[7])/2, b[3]), (b[4], b[5], b[7]-b[6])) for b in around]+[(frame(pallet[1], pallet[2], PALLET/2, pallet[3]), (pallet[4], pallet[5], PALLET))]+(behind(name, rails) if rails is not None else [])
    with tempfile.TemporaryDirectory() as tmp:
        for far in (1.9, 1.7, 1.5, 1.3, 1.1, .95):                               # robot centre to tote centre: from the approach point to the pad
            lines, true = [], []
            for i in range(n):
                tote = frame(tx+rng.uniform(-.05, .05), ty+rng.uniform(-.05, .05), PALLET+DOCK['tote']['body'][5]/2, math.radians(ta+rng.uniform(-5, 5))); a = math.radians(ta); me = frame(tx-far*math.cos(a)+rng.uniform(-.05, .05), ty-far*math.sin(a)+rng.uniform(-.05, .05), 0, a+math.radians(rng.uniform(-4, 4)))
                scene = fixed+[(tote@frame(*b[:3], 0), b[3:]) for b in DOCK['tote'].values()]; f = f'{tmp}/{i}.f32'; picture(me@M, scene).tofile(f); true.append(np.linalg.inv(me)@tote); lines.append(' '.join(map(str, (f, W, H, F, F, W/2, H/2, *M.ravel(), CAM['noise'], CAM['dropout'], i+1))))
            out = subprocess.run([tool], input='\n'.join(lines)+'\n', capture_output=True, text=True, check=True).stdout.splitlines(); assert len(out) == n, out[:2]; good = []
            for ln, T in zip(out, true):
                q = ln.split(); P = np.array(q[9:25], float).reshape(4, 4)
                if q[1] == '1' and float(q[2]) >= .5:                            # the supervisor takes nothing below this confidence
                    good.append((float(np.hypot(*(P-T)[:2, 3])), abs(math.degrees(math.remainder(math.atan2(P[1, 0], P[0, 0])-math.atan2(T[1, 0], T[0, 0]), 2*math.pi)))))
            e, w = max((g[0] for g in good), default=None), max((g[1] for g in good), default=None); rows.append({'station': name, 'rails': {None: 'none', False: 'empty', True: 'with a load'}[rails], 'distance_m': far, 'pictures': n, 'found': len(good), 'worst_m': e and round(e, 4), 'worst_deg': w and round(w, 2), 'ok': len(good) >= SHARE*n and e <= NEAR and w <= TURN, 'wrong_pose': sum(g[0] > NEVER for g in good)}); print(rows[-1], flush=True)
    return rows


if __name__ == '__main__':
    sys.exit(main(int(sys.argv[1]) if len(sys.argv) > 1 else 20))
