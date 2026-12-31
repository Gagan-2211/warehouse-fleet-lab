#!/usr/bin/env python3
"""Checks the routes that are new in Phase 5, without a simulator: cuts at hold lines, the repair loop, recovery of a broken robot. usage: test_routes.py [N cuts, default 1500]   writes results/offline/routes.json
For every route: joins without a jump, never against a lane's direction (reversing aside), planned distance to every solid, hold lines only where a robot may wait."""
import json
import math
import os
import random
import sys
from multiprocessing import Pool

import numpy as np

from routes import D, G, J, LANES, ROOT, keyed, place, route      # first, it knows where validate.py is
import validate as V
from test_anywhere import check

BOXES = [b for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if b[0] != 'FLOOR']; BAYS = [c['id'] for c in D['chargers']]; IDS = [s['id'] for s in D['stations']]


def flaws(r):
    """(problems, smallest planned distance of the centre to a solid)"""
    bad = []; own = [b for b in BOXES if b[0] != r.bay]; low = V.clearance(r.xy, own)[0]
    if np.hypot(*np.diff(r.xy, axis=0).T).max() > .12:
        bad.append('jump')
    for a, b, back in r.sec:
        if b-a < 3:
            continue
        w = np.unwrap(np.arctan2(*np.diff(r.xy[a:b+1], axis=0).T[::-1]))
        if not back and abs(np.diff(w)).max() > .35:
            bad.append(f'sharp bend near {r.xy[a+int(abs(np.diff(w)).argmax())].round(1)}')
        if back and (math.cos(w[0]-r.yaw[a]) > -.95):
            bad.append('reverses in a wrong direction')
        for (p, q) in () if back else LANES.values():
            n = np.hypot(*(q-p)); u = (q-p)/n; z = r.xy[a:b]-p; s, off = z@u, abs(z@np.array([-u[1], u[0]])); on = (s > .1) & (s < n-.1) & (off < .3)
            if (on & (np.cos(w)*u[0]+np.sin(w)*u[1] < -.5)).any():
                bad.append(f'wrong way at {r.xy[a:b][on][0].round(1)}')
    if any(not any(a <= h <= b and not back for a, b, back in r.sec) or r.gates[h] for h in r.holds if (h, 'hitch') not in r.stops):
        bad.append('hold line in a gate or in a reverse move')
    return bad, low


def cut(seed):
    """A random route, cut at a random hold line, sometimes twice, with one closed lane or junction ahead."""
    rng = random.Random(seed); r = route(rng.choice(BAYS), rng.choice(IDS)); out = []
    for _ in range(1+(seed % 3 == 0)):
        h = rng.choice([x for x in r.holds if x < r.last]); goal = rng.choice(('home', 'station')); shut = ()
        if rng.random() < .6:
            z = rng.randrange(h, r.last); shut = (place(*r.xy[z]),); shut = () if shut[0].startswith(('CHG', 'GATE')) else shut
        n = route(r.key, h, goal, shut)
        if n is None:
            return seed, 'no way', [], 9
        if n.key != keyed(json.loads(json.dumps(n.key))) or route(*n.key) is not n:
            out.append('the key does not lead back to the route')
        if not np.array_equal(n.xy[:h+1], r.xy[:h+1]) or [x for x in n.holds if x <= h] != [x for x in r.holds if x <= h]:
            out.append('the part before the cut changed')
        if shut and shut[0] not in ('J-HW', 'J-HA', 'J-HB', 'J-HE', place(*r.xy[h])) and any(place(*p) in shut and (shut[0] not in J or math.dist(p, J[shut[0]]) < 1) for p in n.xy[h+16::4]):      # the apron junctions lie in front of the bays
            out.append(f'drives through closed {shut}')
        if goal == 'home' and h < r.station and (n.station != n.last or n.stops) or np.hypot(*(n.xy[-1]-G[r.bay]['work'][:2])) > .06:
            out.append('does not end at home')
        r = n
    bad, low = flaws(r); return seed, r.key[2] if len(r.key) == 4 else 'base', out+bad, low


def tow(job):
    """Recovery of a robot standing somewhere on a lane; then the same with the route exchanged on the way there, with a lane closed ahead. Checked by test_anywhere.py."""
    bay, ln, s = job; a, b = LANES[ln]; u = (b-a)/np.hypot(*(b-a)); p = a+u*s; spot = ('TOW', round(float(p[0]), 3), round(float(p[1]), 3), round(math.atan2(u[1], u[0]), 3)); n = route(bay, spot, ())
    if n is None:
        return ln, s, None, [], 9
    out, one, two, worst, fold, _, back = check(n, spot); out = list(out); clear = min(one, two); rng = random.Random(f'{bay}{ln}{s}'); hitch = n.stops[0][0]; early = [x for x in n.holds if 0 < x < hitch-3/.05]; cuts = 0
    for h in rng.sample(early, min(2, len(early))):
        z = place(*n.xy[rng.randrange(h+20, hitch-20)]); shut = () if z.startswith(('CHG', 'GATE')) or z == place(*n.xy[h]) else (z,); m = route(n.key, h, 'station', shut)
        if m is not None:
            o, c1, c2, w2, f2, *_ = check(m, spot); cuts += 1; clear, fold, worst = min(clear, c1, c2), max(fold, f2), min(worst, w2); out += [f'exchanged at {h}, closed {shut}: {x}' for x in o]
            if not np.array_equal(m.xy[:h+1], n.xy[:h+1]) or [w for _, w in m.stops] != ['hitch', 'drop'] or route(*keyed(json.loads(json.dumps(m.key)))) is not m:
                out.append('the exchanged route does not continue the old one')
    return ln, s, float(n.t[n.stops[1][0]]-n.t[hitch]), out, clear, round(fold), back, round(worst, 3), cuts


if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 1500
    spots = [(BAYS[(i+j) % 8], ln, round(s, 2)) for i, ln in enumerate(sorted(LANES)) if not ln.startswith(('RP', 'GATE')) for j, s in enumerate(np.arange(-1.4, np.hypot(*(LANES[ln][1]-LANES[ln][0]))+.01, .4))]
    stand = lambda ln, s: V.clearance((LANES[ln][0]+(LANES[ln][1]-LANES[ln][0])/np.hypot(*(LANES[ln][1]-LANES[ln][0]))*s)[None], BOXES)[0] >= .6      # every route keeps 0.64 m to solids: nobody breaks down closer to one, e.g. behind the end of a yard lane
    no = [x[1:] for x in spots if not stand(*x[1:])]; spots = [x for x in spots if stand(*x[1:])]; print(f'{len(no)} places left out, a solid is there or closer than 0.6 m: {no}')
    with Pool(int(os.environ.get('PROCESSES', 10))) as p:
        c, t = p.map(cut, range(n), chunksize=20), p.map(tow, spots, chunksize=2)
    bad = [x for x in c if x[2]]; print(f"{n} cut routes: {sum(x[1] == 'no way' for x in c)} without a way, {len(bad)} with a problem; closest planned distance to a solid {min(x[3] for x in c):.3f} m"); print(*bad[:8], sep='\n')
    ok = [x for x in t if x[2] is not None]; wrong = [x for x in t if x[3]]; lanes = {}
    for x in t:
        lanes.setdefault(x[0], []).append(x[2] is not None)
    print(f"{len(t)} places for a broken robot: {len(ok)} can be reached and towed away, also with {sum(x[8] for x in ok)} routes exchanged on the way there; {len(wrong)} with a problem; closest planned distance of either robot to a solid {min(x[4] for x in ok):.3f} m, largest hinge angle {max(x[5] for x in ok)} deg, {sum(x[6] for x in ok)} pulled at the back, axles never closer than {min(x[7] for x in ok)} m"); print(*wrong[:8], sep='\n'); print('share of places per lane:', {k: f'{sum(v)}/{len(v)}' for k, v in lanes.items()})
    home = [flaws(route(b, 'REPAIR', ())) for b in BAYS]; print('from the repair bay home:', [round(h[1], 2) for h in home], [h[0] for h in home if h[0]] or 'no problem')
    os.makedirs(ROOT+'/results/offline', exist_ok=True); json.dump({'result': 'FAIL' if bad or wrong or any(h[0] for h in home) else 'PASS', 'cuts': n, 'cut_problems': len(bad), 'cut_clearance_m': round(min(x[3] for x in c), 3), 'places': len(t), 'towable': len(ok), 'tow_problems': len(wrong), 'tow_clearance_m': round(min(x[4] for x in ok), 3), 'tow_cuts': sum(x[8] for x in ok), 'hinge_deg': max(x[5] for x in ok), 'per_lane': {k: [sum(v), len(v)] for k, v in lanes.items()}}, open(ROOT+'/results/offline/routes.json', 'w'), indent=1); sys.exit(bool(bad or wrong or any(h[0] for h in home)))
