#!/usr/bin/env python3
"""Reads config/scenarios.yaml. usage: scenarios.py NAME RUN_DIR POLICY   writes RUN_DIR/scenario.json, prints the robots of the run and, if there is one, the place of the box"""
import json
import math
import random
import sys

import yaml

from market import CFG, task
from payload import PAY, PLACES
from routes import D, DOCKS, J, LANES, ROADS, ROOT

FILE = yaml.safe_load(open(ROOT+'/config/scenarios.yaml'))


def load(name):
    if name in FILE and name != 'streams':
        c = FILE[name]; jobs = [task(f'T{i+1:02}', s, at, o.get('prio', 1), at+o['due'] if 'due' in o else None, service_s=o.get('service'), cancel=o.get('cancel'), pair=o.get('pair'), needs=o.get('needs'), joint_s=float(o.get('joint', 0)), load=o.get('load'), to=o.get('to')) | {x: o[x] for x in ('cancel_loaded',) if x in o} for i, (at, s, o) in enumerate((*q, {})[:3] for q in c['tasks'])]
        return {'name': name, 'title': c['title'], 'battery': c['robots'], 'tasks': jobs, 'closed': c.get('closed', []), 'trouble': c.get('trouble', {}), 'expect': c.get('expect', {}), 'policy': 'cost', 'limit_s': c.get('limit_s', 900), 'box': middle(c['box']) if 'box' in c else None, **site(c), **totes(c, jobs), **loads(c, jobs)}
    kind, seed = name.rsplit('_', 1); c = FILE['streams'][kind]; rng = random.Random(f'{kind} {seed}'); t, jobs = 3.0, []; ids = [s['id'] for s in D['stations']]
    for i in range(c['tasks']):
        jobs.append(task(f'T{i+1:02}', rng.choice(ids), round(t, 1), rng.choice((1, 1, 1, 2)), round(t+rng.uniform(150, 330), 1) if rng.random() < .5 else None)); t += rng.expovariate(1/c['gap_s'])
    real = {}
    if c.get('freight'):                                                         # Phase 9: two tasks of the stream become real loads, without a deadline: only one robot can do them, so both rules have to give them to the same one
        for i, (a, b) in zip(sorted(rng.sample(range(len(jobs)), 2)), (('RCV-1D', 'STO-A1E'), ('STO-A1E', 'DSP-1D'))):
            jobs[i] = task(jobs[i]['id'], a, jobs[i]['at'], jobs[i]['priority'], load='KLT-1', to=b)
        z = {'loads': {'KLT-1': 'RCV-1D'}}; real = {**totes(z, jobs), **loads(z, jobs)}
    battery = {k: round(rng.uniform(*c['battery'])) for k in CFG['robots']}; mess, trouble, title = site({}), {}, f"random stream, {c['tasks']} tasks about {c['gap_s']} s apart, seed {seed}"
    if c.get('trouble'):                                                         # the same trouble for both policies: it belongs to places, times and tasks, not to the robot that happens to win
        a, b = rng.sample(jobs, 2); h = rng.choice(jobs); lanes = c['fault_lanes']; ln = rng.choice(lanes); tl = rng.choice([x for x in c['tile_lanes'] if x[:-2] != ln[:-2]]); mess = site({'work': {q['id']: round(rng.uniform(40, 130)) for q in (a, b)}, 'faults': [{'lane': ln, 'at': round(rng.uniform(.3, .7), 2), 'after_s': round(rng.uniform(20, 120))}], 'tiles': [{'lane': tl, 'at': .5, 'until_s': round(rng.uniform(200, 400))}]})
        trouble = {rng.choice(sorted(CFG['robots'])): {'drain': {'from_s': round(rng.uniform(20, 100)), 'until_s': 260, 'W': round(rng.uniform(60, 160))}}}; first, second = rng.choice(c['joint']); h.update(station=first, pair=second, needs='lift', joint_s=8.0); title += ', with longer work, a drive fault, a broken tile, a power drain and a joint job'
    return {'name': name, 'title': title, 'battery': battery, 'tasks': jobs, 'closed': [], 'trouble': trouble, 'expect': {'any': True} if trouble else {}, 'policy': 'cost', 'limit_s': 2400 if real else 1500, 'box': None, **mess, **real}


def site(c):
    """Facts of the place that a robot only finds out there: how long the work really takes, broken tiles, a drive fault for whoever passes a place on a lane after a given time."""
    tiles, faults, clear = [], [], []
    for i, z in enumerate(c.get('tiles', [])):
        x, y = on_lane(z['lane'], z['at'])[:2] if 'lane' in z else z['at']; tiles.append({'id': f'TILE-{i+1}', 'box': [round(v, 2) for v in (x-.2, y-.2, x+.2, y+.2)], 'from_s': z.get('from_s', 0), **({'until_s': z['until_s']} if 'until_s' in z else {})}); clear += [{'id': f'TILE-{i+1}', 'at': z['until_s']+1}] if 'until_s' in z else []
    for i, z in enumerate(c.get('faults', [])):
        f = {'id': f'FAULT-{i+1}', **{k: v for k, v in z.items() if k not in ('lane', 'at')}}
        if 'lane' in z:
            x, y, w = on_lane(z['lane'], z['at']); f.update(lane=z['lane'], at=[round(x, 2), round(y, 2)], yaw=round(w, 4))
        faults.append(f)
    return {'site': {'work': c.get('work', {}), 'tiles': tiles, 'fault': faults}, 'clear': clear, 'snap_N': c.get('drawbar_breaks_N')}


def totes(c, jobs):
    """Phase 7: where the totes really stand, for building the world and for the scorer. No robot program reads these places. Nothing at all is added to a scenario without docking stations.
    totes: {RCV-1D: {off: [dx, dy, degrees]}} moves one from its nominal place, {missing: true} leaves the pallet empty."""
    z = c.get('totes', {}); used = sorted({q['station'] for q in jobs} & set(DOCKS) | {p for p in places(c, jobs) if p in DOCKS}); assert set(z) <= set(used), z
    place = lambda s: None if z.get(s, {}).get('missing') else [round(a+b, 4) for a, b in zip(DOCKS[s]['tote'], z.get(s, {}).get('off', (0, 0, 0)))]; return {'dock': {s: place(s) for s in used}} if used else {}


def places(c, jobs):
    """Phase 8: where this scenario needs a pair of rails."""
    return sorted({p for q in jobs if q.get('load') for p in (q['station'], q['to'])} | {v if isinstance(v, str) else v['at'] for v in c.get('loads', {}).values()})


def loads(c, jobs):
    """Phase 8: the loads of the run. Nothing is added to a scenario without any. loads: {KLT-1: RCV-1D}, or {KLT-1: {at: RCV-1D, off: [along, sideways, degrees], kg: 9, missing: true, unknown: true}}.
    off, kg and missing are true facts, only for building the world and for the scorer; the hub believes `at`. unknown: stands there, but not in the hub's books. fork_faults: see payload.PointRig and handler.cpp."""
    z = {k: {'at': v} if isinstance(v, str) else dict(v) for k, v in c.get('loads', {}).items()}; f = c.get('fork_faults', {})
    assert {q['load'] for q in jobs if q.get('load')} <= {k for k, v in z.items() if not v.get('unknown')} and all(v['at'] in PLACES for v in z.values()) and len({v['at'] for v in z.values()}) == len(z) and set(f) <= set(PAY['robots']) and (z or not f), z
    return {'loads': z, 'places': places(c, jobs), 'fork_faults': f} if z else {}


def rise(c):
    """Phase 8: the made-up failures that begin with an event (payload.aroused), for the point robots; the real ones find them in their own trouble."""
    return {k: z for k, v in c['trouble'].items() if (z := {x: v[x] for x in ('dies_loaded_s', 'drain_handling') if x in v})}


def on_lane(name, f):
    """Point at fraction f of a lane, and its direction."""
    a, b = LANES[name]; return a[0]+f*(b[0]-a[0]), a[1]+f*(b[1]-a[1]), math.atan2(b[1]-a[1], b[0]-a[0])


def middle(road):
    """Centre of the lane at the middle of a one-way road."""
    a, b = J[ROADS[road]['from']], J[ROADS[road]['to']]; return [round((a[0]+b[0])/2, 2), round((a[1]+b[1])/2, 2)]


if __name__ == '__main__':
    c = load(sys.argv[1]); c['policy'] = sys.argv[3]; json.dump(c, open(sys.argv[2]+'/scenario.json', 'w'), indent=1); print(','.join(sorted(c['battery'])), ','.join(map(str, c['box'])) if c['box'] else '')
