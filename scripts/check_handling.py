#!/usr/bin/env python3
"""Is the fork of config/payload.yaml possible at all? Sizes, reach, balance, friction and free room, by arithmetic and from the world file. No simulator, no ROS, less than a second.
This is a feasibility check. It says nothing about how the simulated or a real mechanism behaves. usage: check_handling.py   exit code 0 = every line ok"""
import math
import os
import re
import sys

import yaml

ROOT = os.environ.get('FLEET_BASE') or os.path.dirname(os.path.dirname(os.path.abspath(__file__))); HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
P = yaml.safe_load(open(HERE+'/config/payload.yaml')); CFG = yaml.safe_load(open(ROOT+'/config/fleet.yaml')); LAY = yaml.safe_load(open(ROOT+'/world/config/layout.yaml'))
BASE = (48.3, -.02, .14); WHEELS = (3.64, 0.0, .0985); CASTER = (.1535, .102); WHEEL_Y = .2022; MU_MIN = .3; STOP = 2.0; TURN = .6*.85      # masses and places from make_run.py; hardest wheel braking; fastest bend in driver.hpp
rows = []


def ok(name, value, good, want):
    rows.append(bool(good)); print(f"{'ok  ' if good else 'FAIL'} {name}: {value} ({want})")


D, F, L, C, R = P['deck'], P['fork'], P['load'], P['checks'], P['rails']; radius = CFG['robot']['radius']
far = {'load on the deck': math.hypot(L['size'][0]/2, L['size'][1]/2), 'deck plate': math.hypot(D['plate'][3]/2, D['plate'][4]/2), 'fork, drawn in': math.hypot(F['stage'][0]/2, F['stage'][1]/2), 'lip in front': math.hypot(D['lip_x']+.005, .17), 'lip beside': math.hypot(.08, D['lip_y']+.005)}
for k, v in far.items():
    ok(f'{k} inside the body radius', f'{v:.3f} m', v <= radius, f'at most {radius}')
stroke = F['reach']/F['stages']; ok('overlap of two fork stages when out', f"{F['stage'][0]-stroke:.3f} m", F['stage'][0]-stroke >= .15, 'at least 0.15')
gap = R['y']-R['width']/2-F['stage'][1]/2; rest = L['size'][1]/2-(R['y']-R['width']/2); ok('room beside the fork between the rails', f'{gap:.3f} m', gap >= C['aside_m'], f"at least the sideways tolerance {C['aside_m']}"); ok('load still on both rails when it is that far off', f"{rest-C['aside_m']:.3f} m", rest-C['aside_m'] >= .02, 'at least 0.02')
ends = min(F['reach']-L['size'][0]/2-R['front'], R['back']-F['reach']-L['size'][0]/2); ok('load inside the rails along', f'{ends:.3f} m', ends >= C['along_m'], f"at least {C['along_m']}"); ok('load beside the lips of the deck', f"{D['lip_y']-.005-L['size'][1]/2:.3f} m", D['lip_y']-.005-L['size'][1]/2 >= C['aside_m'], f"at least {C['aside_m']}")
ok('raised load above the lips', f"{F['high']-F['below']-D['lip_h']:.3f} m", F['high']-F['below']-D['lip_h'] >= .02, 'at least 0.02'); ok('fork below the rails', f"{F['below']:.3f} m", F['below'] >= .01, 'at least 0.01')

# balance with the fork right out: moments about the front casters, the first thing the robot would tip over
def balance(kg):
    edge = CASTER[0]; parts = [BASE[:2], WHEELS[:2], (D['kg'], 0.0), (4*F['support']['mass_kg'], 0.0), (F['carriage_kg'], 0.0), *((F['stage_kg'], stroke*(i+1)) for i in range(F['stages'])), (kg, F['reach'])]; down = sum(m*(x-edge) for m, x in parts if x > edge); up = sum(m*(edge-x) for m, x in parts if x <= edge); return up/down


ok('balance with the rated load right out', f"{balance(C['rated_kg']):.2f}", balance(C['rated_kg']) >= 1.5, 'restoring moment at least 1.5 times'); ok('balance with one half more than rated, before it is refused', f"{balance(1.5*C['rated_kg']):.2f}", balance(1.5*C['rated_kg']) > 1.05, 'above 1.05: it can still be put back')
parts = [(BASE[0], BASE[2]), (WHEELS[0], WHEELS[2]), (D['kg'], .89), (4*F['support']['mass_kg'], .023), (F['carriage_kg']+F['stages']*F['stage_kg'], .9), (C['rated_kg'], D['top']+L['size'][2]/2)]; high = sum(m*z for m, z in parts)/sum(m for m, _ in parts); mid = BASE[0]*BASE[1]/sum(m for m, _ in parts); feet = [(0, -WHEEL_Y), (CASTER[0], -CASTER[1]), (CASTER[0], CASTER[1]), (0, WHEEL_Y), (-.1895, CASTER[1]), (-.1895, -CASTER[1])]; narrow = min(((q[0]-p[0])*(0-p[1])-(q[1]-p[1])*(mid-p[0]))/math.dist(p, q) for p, q in zip(feet, feet[1:]+feet[:1])); a = 9.81*narrow/high      # distance to the nearest edge between two points of support
ok('height of the common centre of mass', f'{high:.3f} m', high < .4, 'below 0.4'); ok('tipping over on the road', f'{a:.1f} m/s2', a >= 1.5*STOP, f'at least 1.5 x the hardest braking {STOP}')
ok('load stays put by friction', f'{MU_MIN*9.81:.2f} m/s2 at mu {MU_MIN}', MU_MIN*9.81 >= 1.4*max(STOP, TURN), f'at least 1.4 x {max(STOP, TURN)}; the lips are only the second line'); weight = 9.81*(F['carriage_kg']+F['stages']*F['stage_kg']+1.5*C['rated_kg']); ok('lift drive strong enough', f"{F['lift_N']} N", F['lift_N'] >= 1.5*weight, f'at least 1.5 x {weight:.0f} N')

# the places: rails inside what already stood there, and nothing overhead between the old and the new height of the robot
world = open(ROOT+'/world/worlds/warehouse.world').read(); st = {s['id']: s for s in LAY['stations']}; tall = D['top']+F['high']-F['below']+L['size'][2]+.05; boxes = []
for name, pose, body in re.findall(r'<model name="([^"]+)">.*?<pose>([^<]+)</pose>(.*?)</model>', world, re.S):
    x, y, z, *_, yaw = map(float, pose.split())
    for q, s in re.findall(r'<collision name="[^"]+">\s*<pose>([^<]+)</pose>\s*<geometry><box><size>([^<]+)</size>', body):
        cx, cy, cz, *_, w = map(float, q.split()); sx, sy, sz = map(float, s.split()); boxes.append((name, x+cx*math.cos(yaw)-cy*math.sin(yaw), y+cx*math.sin(yaw)+cy*math.cos(yaw), yaw+w, sx, sy, z+cz-sz/2, z+cz+sz/2))
low = [b for b in boxes if .85 <= b[6] < tall]; ok(f'nothing solid begins between 0.85 m and {tall:.2f} m, where only the load would hit it', [b[0] for b in low] or 'none', not low, 'none')
for p, how in P['places'].items():
    s = st[p.removesuffix('D') if p.endswith('D') else p]; x, y, w = s['work']; w = math.radians(w); at = lambda d: (x+d*math.cos(w), y+d*math.sin(w)); target = next(b for b in boxes if b[0] == s['target']); u, v = at(R['front'])[0]-target[1], at(R['front'])[1]-target[2]; c, k = math.cos(target[3]), math.sin(target[3]); inside = abs(c*u+k*v) <= target[4]/2+1e-6 and abs(c*v-k*u)+R['y']+R['width']/2 <= target[5]/2+1e-6
    ok(f"rails of {p} inside the old outline of {s['target']}", f"front {R['front']} m", inside, 'so no route comes nearer to a solid than before'); road = math.dist(s['approach'][:2], s['work'][:2]); ok(f'straight run up to {p}', f'{road:.2f} m', road >= .7, 'at least 0.7')
print(f"{sum(rows)} of {len(rows)} ok"); sys.exit(not all(rows))
