#!/usr/bin/env python3
"""Can a broken robot be fetched wherever it stands, turned any way? No simulator, planned paths only. usage: test_anywhere.py [random places per region, default 60] [seed, default 1]   writes results/offline/anywhere.json
Places: every station pad, lanes, aisles, junctions, yard, repair loop, charging bays and any free floor; the eight headings 0, 45 ... 315 degrees and random ones. A place counts only if a robot can stand there: body 1 cm clear of every solid.
Each route is checked with this file's own trailer and with score.py's lane rule, not with the planner's figures. What cannot be fetched is listed with its reason, not left out."""
import collections
import json
import math
import os
import random
import sys
import time
from multiprocessing import Pool

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import numpy as np

from routes import AXLES, D, DOCKS, G, LANES, ROOT, place, route, refusal, keyed      # first, it knows where validate.py is
import validate as V
from score import CFG, LIM, lanes_of

BOXES = [b for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if b[0] != 'FLOOR' and b[6] < CFG['robot']['height']]; BODY = CFG['robot']['radius']; BAYS = [c['id'] for c in D['chargers']]; clear = lambda xy: np.min([V.dist(np.atleast_2d(xy)[:, 0], np.atleast_2d(xy)[:, 1], b) for b in BOXES], axis=0)
wrong = lambda xy: lanes_of(xy[:-1], np.diff(xy, axis=0)/.25, np.full(len(xy)-1, .25))[0]      # as if driven at 0.2 m/s


def check(r, spot):
    """(problems, tower to solids, towed to solids, smallest axle distance, largest hinge angle, hinge at the hitch, pulled at the back?)"""
    _, x, y, w = spot; p = np.array([x, y]); out = []; hitch, drop = (i for i, _ in r.stops); own = [b for b in BOXES if b[0] != r.bay]; tower = min(float(V.dist(r.xy[:, 0], r.xy[:, 1], b).min()) for b in own)
    if np.hypot(*np.diff(r.xy, axis=0).T).max() > .12:
        out.append('jump')
    turn = lambda a: math.remainder(a, 2*math.pi); e = r.yaw[hitch]; pin = r.xy[hitch]-.35*np.array([math.cos(e), math.sin(e)]); ends = [math.dist(pin, p+s*.35*np.array([math.cos(w), math.sin(w)])) for s in (1, -1)]; back = ends[1] < ends[0]
    if min(ends) > .02:
        out.append(f'hitch points {min(ends):.3f} m apart')
    lean = abs(turn(e-w-math.pi*back))
    if lean > .8:
        out.append(f'hinge folded by {math.degrees(lean):.0f} degrees at the hitch')
    for a, b, rev in r.sec:
        if b-a > 2:
            h = np.arctan2(*np.diff(r.xy[a:b], axis=0).T[::-1]); q = np.unwrap(h)
            if not rev and abs(np.diff(q)).max(initial=0) > .35 or rev and math.cos(h[0]-r.yaw[a]) > -.95:
                out.append(f'bad bend or reverse near {r.xy[a].round(1)}')
    last = next(a for a, b, _ in r.sec if a <= hitch <= b); near = float(np.hypot(*(r.xy[:last]-p).T).min())      # up to the place where it starts to reverse
    if near < .9:
        out.append(f'passes the broken robot at {near:.2f} m')
    if np.hypot(*np.diff(r.xy[last:hitch+1], axis=0).T).sum() > 3.4:
        out.append('reverses too far')
    c, worst, fold, trail = p.copy(), 9.0, 0.0, []
    for i in range(hitch, drop+1):
        h = r.yaw[i] if i < drop else math.pi/2; pin = r.xy[i]-.35*np.array([math.cos(h), math.sin(h)]); v = pin-c; c = pin-.35*v/np.hypot(*v); trail.append(c); worst = min(worst, float(np.hypot(*(r.xy[i]-c)))); fold = max(fold, abs(turn(h-math.atan2(*v[::-1]))))
    t = np.array(trail); towed = float(clear(t).min()); against = wrong(r.xy[:last+1])+wrong(r.xy[hitch:drop+1])+wrong(r.xy[drop+1:])+wrong(t)
    if against > .1:
        out.append(f'against a lane: {wrong(r.xy[:last+1]):.2f} m on the way there, {wrong(r.xy[hitch:drop+1]):.2f} in tow, {wrong(r.xy[drop+1:]):.2f} home, {wrong(t):.2f} the towed one')
    if tower < .55 or towed < min(.5, float(clear(p)[0])-.03):
        out.append(f'tower {tower:.2f} m, towed robot {towed:.2f} m from a solid')
    if worst < AXLES-.08 or np.hypot(*(t[-1]-(19.9, 3.3))) > .06:
        out.append(f'axles {worst:.3f} m apart, ends at {t[-1].round(2)}')
    if any(not any(a <= h <= b and not rev for a, b, rev in r.sec) or r.gates[h] for h in r.holds if h != hitch):
        out.append('hold line in a gate or in a reverse move')
    return out, tower, towed, worst, math.degrees(fold), math.degrees(lean), back


def one(job):
    region, bay, x, y, w = job; spot = ('TOW', round(x, 3), round(y, 3), round(w, 3)); t = time.perf_counter(); r = route(bay, spot, ()); took = time.perf_counter()-t
    if r is None:
        return job, refusal(bay, spot), None, took
    got = check(r, spot); rng = random.Random(f'{job}'); early = [h for h in r.holds if 0 < h < r.stops[0][0]-60]
    if early:                                                                    # the route exchanged on the way there
        h = rng.choice(early); m = route(r.key, h, 'station', ())
        if m is not None:
            got[0].extend(f'exchanged at {h}: {z}' for z in check(m, spot)[0]); route(*keyed(json.loads(json.dumps(m.key)))) is m or got[0].append('the key does not lead back to the route')
    return job, '', got, took


def places(n, rng):
    turns = [math.radians(a) for a in range(0, 360, 45)]; out = [(('station in an aisle' if s.startswith('STO') else 'shelter'), *G[s]['work'][:2], a) for s in sorted(k for k in G if k[:3] in ('RCV', 'TRN', 'PNP', 'QA-', 'DSP', 'STO') and k not in DOCKS) for a in turns]
    def lane(names):
        ln = rng.choice(names); a, b = LANES[ln]; f = rng.uniform(-.2, 1.1); q = a+f*(b-a); return q[0]+rng.uniform(-.35, .35), q[1]+rng.uniform(-.35, .35)
    group = lambda *s: sorted(k for k in LANES if k.startswith(s)); of = {'road': group('S', 'E', 'N', 'W', 'X'), 'aisle': group('A1', 'A2', 'A3', 'A4'), 'yard': group('APR'), 'repair loop': group('RP'), 'gate': group('GATE')}
    make = {k: (lambda v=v: lane(v)) for k, v in of.items()}; make['charging bay'] = lambda: (G[rng.choice(BAYS)]['work'][0]+rng.uniform(-.1, .1), rng.uniform(1.3, 2.4)); make['any free floor'] = lambda: (rng.uniform(.5, 39.5), rng.uniform(.5, 27.5))
    for region, f in make.items():
        i = 0
        while i < n:
            x, y = f()
            if clear((x, y))[0] >= BODY+.01:
                out.append((region, x, y, turns[i % 8] if i % 2 else rng.uniform(0, 2*math.pi))); i += 1
    return [(r, rng.choice([b for b in BAYS if abs(G[b]['work'][0]-x) > 1 or y > 3]), float(x), float(y), math.remainder(a, 2*math.pi)) for r, x, y, a in out]


if __name__ == '__main__':
    n, seed = (int(a) for a in (sys.argv[1:]+['60', '1'][len(sys.argv)-1:])); jobs = places(n, random.Random(seed))
    with Pool(int(os.environ.get('PROCESSES', 10))) as p:
        res = p.map(one, jobs, chunksize=2)
    table = collections.defaultdict(lambda: [0, 0]); why = collections.Counter(); bad = [(j, g[0]) for j, _, g, _ in res if g and g[0]]
    for j, no, g, _ in res:
        table[j[0]][0] += g is not None; table[j[0]][1] += 1
        if no:
            why[j[0], no.split(' (')[0]] += 1
    ok = [g for *_, g, _ in res if g]; sums = {'places': len(res), 'fetched': len(ok), 'pulled_at_the_back': sum(g[6] for g in ok), 'at_an_angle': sum(g[5] > 5 for g in ok), 'problems': len(bad), 'tower_clear_m': round(min(g[1] for g in ok), 3), 'towed_clear_m': round(min(g[2] for g in ok), 3), 'axles_min_m': round(min(g[3] for g in ok), 3), 'hinge_max_deg': round(max(g[4] for g in ok)), 'slowest_plan_s': round(max(t for *_, t in res), 2)}
    print(sums); [print(f'{k:20} {a:4} of {b:4}') for k, (a, b) in table.items()]; [print('  cannot be fetched', c, *k) for k, c in why.most_common()]; [print('PROBLEM', *b) for b in bad[:12]]
    for need in ('shelter',):                                                    # a robot that takes shelter has to be fetchable from there, whichever way it is turned
        assert table[need][0] >= .9*table[need][1], f'{need}: {table[need]}'
    json.dump({'result': 'FAIL' if bad else 'PASS', 'seed': seed, **sums, 'regions': table, 'refused': [[*k, c] for k, c in why.most_common()], 'refused_places': [[*j, no] for j, no, g, _ in res if no]}, open(ROOT+'/results/offline/anywhere.json', 'w'), indent=1); sys.exit(bool(bad))
