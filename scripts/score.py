#!/usr/bin/env python3
"""Scores a recorded run of the fleet hub. Driving: against the limits in config/fleet.yaml, from true poses and the collision boxes in the run's world file.
Auctions: audit.py recomputes the rules from the raw log. Outcome: what config/scenarios.yaml expected before the run. Then the key figures of the work done.
usage: score.py RUN_DIR [--quiet]   writes RUN_DIR/result.json and prints a table; exit code 0 = PASS
       score.py --selftest          perfect made-up runs must pass, and each planted fault must be caught"""
import csv
import json
import math
import os
import re
import sys

import numpy as np
import yaml

from audit import audit
from market import B, points
from payload import PAY, judge
from routes import AXLES, DOCK, G, N, ROADS, ROOT, Parked, gate_at, keyed, place, route
import validate as V
from peers import apart

RESERVE = B['reserve_pct']; HUB = yaml.safe_load(open(ROOT+'/config/hub.yaml'))

CFG = yaml.safe_load(open(ROOT+'/config/fleet.yaml')); LIM, RAD = CFG['limits'], CFG['robot']['radius']
LANES = [(f'{r}.{d}', *(np.array(N[f'{r}.{d}.{e}'], float) for e in ('start', 'end'))) for r in ROADS for d in 'FR' if f'{r}.{d}.start' in N]
wrap = lambda a: (a+math.pi) % (2*math.pi)-math.pi; STOP_S, STOP_M = 2.0, .70      # Phase 3's limits for a fleet stop, declared in its results/stop_limit_declared.txt


def lanes_of(P, v, dt):
    """Metres driven against the direction of the lane the robot is in, and the names of those lanes."""
    sp = np.hypot(*v.T); best = np.full(len(P), .65); dot = np.zeros(len(P)); name = np.full(len(P), '', object)
    for n, a, b in LANES:
        ln = np.hypot(*(b-a)); u = (b-a)/ln; s = (P-a)@u; d = abs((P-a)@np.array([-u[1], u[0]])); m = (s > .3) & (s < ln-.3) & (d < best); best[m] = d[m]; dot[m] = (v@u)[m]/np.maximum(sp[m], 1e-6); name[m] = n
    m = (sp > .05) & (dot < -.5); return float((sp*dt)[m].sum()), sorted(set(name[m]))


def dockings(ev, dock, T):
    """Phase 7: every docking against the place where the tote truly stands, for as long as the robot has to hold it. The robot's own figures are only copied. dock: from scenario.json; T: true t, x, y, yaw of every robot."""
    out = []; lim, far = DOCK['limits'], DOCK['supervisor']['standoff']
    for e in ev:
        if e['event'] == 'DOCKED':
            d = {'t': e['t'], 'robot': e['robot'], 'task': e['task'], 'station': e['station'], 'attempt': e['attempt'], 'seconds': e.get('seconds'), 'recoveries': e.get('recoveries', 0), 'own_error_m': e.get('error_m'), 'own_error_deg': e.get('error_deg'), 'ok': False}; tote, q = (dock or {}).get(e['station']), T[e['robot']]; q = q[(q[:, 0] >= e['t']) & (q[:, 0] <= e['t']+lim['hold_s'])]
            if tote and len(q):
                a = math.radians(tote[2]); m = float(np.hypot(q[:, 1]-tote[0]+far*math.cos(a), q[:, 2]-tote[1]+far*math.sin(a)).max()); w = math.degrees(float(abs(wrap(q[:, 3]-a)).max())); d.update(error_m=round(m, 4), error_deg=round(w, 2), ok=m <= lim['position_m'] and w <= lim['heading_deg'])
            out.append(d)
    return out


def score(run):
    ev = [json.loads(ln) for ln in open(run+'/events.jsonl')]; ready = next((e['t'] for e in ev if e['event'] == 'READY'), None); end = next((e['t'] for e in ev if e['event'] == 'END'), None); faults = [e for e in ev if e['event'] == 'FAULT']
    scene = json.load(open(run+'/scenario.json')); want = scene['expect']; T = {}
    for r in csv.DictReader(open(run+'/truth.csv')):
        T.setdefault(r['robot'], []).append([float(r[k]) for k in ('t', 'x', 'y', 'yaw')])
    T = {k: np.array(v) for k, v in sorted(T.items())}; lost = set(T) if want.get('fleet_stop') else {f['robot'] for f in faults}; B = {}
    for r in csv.DictReader(open(run+'/belief.csv')) if os.path.exists(run+'/belief.csv') else []:
        B.setdefault(r['robot'], []).append([float(r[k]) for k in ('t', 'x', 'y')]+[float(r.get('real_pct') or r.get('pct') or 100), float(r['state'] == 'TOWED')])
    solids = [b for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if b[0] != 'FLOOR' and b[6] < CFG['robot']['height']]
    box = os.path.exists(run+'/run.world') and re.search(r'SURPRISE-BOX.*?<pose>(\S+) (\S+)', open(run+'/run.world').read())
    if box:
        solids.append(('SURPRISE-BOX', float(box[1]), float(box[2]), 0, .6, .6, 0, .6))
    loads, spilt = scene.get('loads') or {}, {(e['robot'], e['load']) for e in ev if e['event'] == 'LOAD LOST' and e['load'] in want.get('lost', [])}; tall = [b for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if CFG['robot']['height'] <= b[6] < PAY['deck']['top']+PAY['load']['size'][2]] if loads else []      # Phase 8: a robot with a load reaches higher
    hits = [json.loads(ln) for ln in open(run+'/contacts.jsonl')]; ref = json.load(open(run+'/referee.json')); robots, xy = {}, {}; fell = [h for h in hits if any((h['robot'], x.split('::')[0]) in spilt for x in (h['a'], h['b']))]; hits = [h for h in hits if h not in fell]      # a load that the scenario pushes off its robot may touch this one robot: counted on its own
    grid = np.arange(max(v[0, 0] for v in T.values()), min(v[-1, 0] for v in T.values()), .02)
    low = solids
    for k, q in T.items():
        solids = low+tall if k in PAY['robots'] else low; q = q[np.r_[True, np.diff(q[:, 0]) > 0]]; bay = CFG['robots'][k]['bay']; P = q[:, 1:3]; dt = np.gradient(q[:, 0]); v = np.c_[np.gradient(P[:, 0], q[:, 0]), np.gradient(P[:, 1], q[:, 0])]
        home = (abs(P[:, 0]-G[bay]['work'][0]) <= .75) & (P[:, 1] <= 2.0); dist = np.array([V.dist(P[:, 0], P[:, 1], b) for b in solids]); own = np.array([b[0] == bay for b in solids])
        ped = float(dist[own].min()) if own.any() else None; dist[np.ix_(own, home)] = 9; i, j = np.unravel_index(dist.argmin(), dist.shape); gap = lambda n: float(dist[[b[0] == n for b in solids]].min())
        visits = []                                                              # every arrival at a station and every return to the bay, checked against the true pose while the robot still stands there
        for e in ev:
            if e['robot'] == k and e['event'] in ('ARRIVED', 'HOME'):
                g = G[e['station'] if e['event'] == 'ARRIVED' else bay]['work']; m = (q[:, 0] >= e['t']-.02) & (q[:, 0] <= e['t']+(.4 if e.get('service_s', 1) else .1)); w = q[m] if m.any() else q[[abs(q[:, 0]-e['t']).argmin()]]; d = float(np.hypot(w[:, 1]-g[0], w[:, 2]-g[1]).max()); a = float(np.degrees(abs(wrap(w[:, 3]-math.radians(g[2])))).max())
                visits.append({'t': round(e['t']-ready, 1), 'what': e['event'], 'at': e.get('station', bay), 'task': e['task'], 'error_m': round(d, 3), 'error_deg': round(a, 2), 'ok': d <= LIM['arrival_m'] and a <= LIM['arrival_deg']})
        off, trips, missing = [0.0], 0, 0                                        # distance from the path it was on: the one of the start, then the one after each exchange
        for x, e in enumerate(ev):
            if e['event'] in ('START', 'REROUTED') and e['robot'] == k:
                trips += e['event'] == 'START'; r = route(*keyed(e['key'])); then = next((o for o in ev[x+1:] if o['robot'] == k and o['event'] in ('HOME', 'REROUTED', 'DISABLED', 'FAULT')), None); on = P[(q[:, 0] >= e['t']) & (q[:, 0] <= (then['t'] if then else q[-1, 0]))][::10]; off += [np.hypot(*(r.xy-p).T).min() for p in on]
                missing += e['event'] == 'START' and not next((o for o in ev[x+1:] if o['robot'] == k and o['event'] in ('HOME', 'DISABLED', 'FAULT')), None)
        hook = [(next((o['t'] for o in reversed(ev[:x]) if o['event'] == 'START' and o['robot'] == k), e['t']), e['t']) for x, e in enumerate(ev) if e['event'] == 'IN FRONT' and e['robot'] == k]; tow = [(e['t'], next((o['t'] for o in ev[x:] if o['event'] in ('REPAIR', 'TOW BROKE') and (o['robot'] == k or o.get('other') == k)), q[-1, 0])) for x, e in enumerate(ev) if e['event'] == 'COUPLED' and e['other'] == k]
        within = lambda spans: np.any([(q[:, 0] >= a) & (q[:, 0] <= b) for a, b in spans], axis=0) if spans else np.zeros(len(q), bool); to_hook = within([(b-20, b) for _, b in hook]); wrong, lanes = lanes_of(P[~to_hook], v[~to_hook], dt[~to_hook]); back = lanes_of(P[to_hook], v[to_hook], dt[to_hook])[0] if to_hook.any() else 0.0
        touch = [h for h in hits if h['robot'] == k]; b = np.array(B.get(k, [[q[0, 0], *P[0], 100, 0]])); sp = np.hypot(*v.T); pct = np.interp(q[:, 0], b[:, 0], b[:, 3]); self_moved = sp*dt*(sp > .02)*~within(tow)
        err = np.hypot(np.interp(b[:, 0], q[:, 0], P[:, 0])-b[:, 1], np.interp(b[:, 0], q[:, 0], P[:, 1])-b[:, 2])
        worst = lambda what: max((v for v in visits if v['what'] == what), key=lambda v: v['error_m'], default={'ok': True}); robots[k] = {'bay': bay, 'trips': trips, 'unfinished_trips': missing, 'lowest_pct': round(float(b[:, 3].min()), 1), 'driven_below_reserve_m': round(float(self_moved[pct < RESERVE].sum()), 3), 'driven_empty_m': round(float(self_moved[pct <= 0].sum()), 3), 'towed_m': round(float((sp*dt)[within(tow)].sum()), 1), 'reverse_to_hitch_m': round(back, 2), 'visits': visits, 'at_station': worst('ARRIVED'), 'at_bay': worst('HOME'), 'contacts': len(touch), 'contact_with': sorted({x.split('::')[0] for h in touch for x in (h['a'], h['b'])}-{k}), 'contact_sensor_messages': ref['contact_messages'].get(k, 0),
                     'transit_clearance_m': round(float(dist[i, j]), 3), 'closest_solid': solids[i][0], 'closest_at': [round(float(a), 2) for a in P[j]]+[place(*P[j])], 'rails_m': {n: round(gap(n), 3) for n in ('RAIL-1', 'RAIL-2', 'RAIL-3')}, 'own_pedestal_m': ped and round(ped, 3),
                     'wrong_way_m': round(wrong, 2), 'wrong_way_lanes': lanes, 'off_path_m': round(float(max(off)), 3), 'localisation_error_m': {'mean': round(float(err.mean()), 3), 'max': round(float(err.max()), 3)},
                     'distance_m': round(float((sp*dt).sum()), 1), 'top_speed': round(float(np.percentile(sp, 99.9)), 2), 'waits': sum(e['event'] == 'WAIT' and e['robot'] == k for e in ev), 'waited_s': round(sum(e.get('waited_s', 0) for e in ev if e['event'] == 'GO' and e['robot'] == k), 1)}
        xy[k] = np.c_[np.interp(grid, q[:, 0], P[:, 0]), np.interp(grid, q[:, 0], P[:, 1])]
    names = list(xy); pair = {'gap_m': None}; gates = {}; tows = []              # a robot being fetched and its tower are close on purpose: from 25 s before the hitch until the tower has left the repair bay. Judged on their own
    for x, e in enumerate(ev):
        if e['event'] == 'IN FRONT':
            off = next((o['t'] for o in ev[x:] if o['event'] in ('REPAIR', 'TOW BROKE', 'GIVES UP') and o['robot'] in (e['robot'], e['other']) or o['event'] == 'DISABLED' and o['robot'] == e['robot']), grid[-1]); on = next((o['t'] for o in ev[x:] if o['event'] == 'COUPLED' and o['robot'] == e['robot']), None); late = 1e9 if any(o['event'] == 'DISABLED' and o['robot'] == e['robot'] and o['t'] == off for o in ev[x:]) else off+90; gone = (grid > off) & (np.hypot(*(xy[e['robot']]-xy[e['other']]).T) > 2*RAD+LIM['robot_gap_m']+.05); tows.append({'tower': e['robot'], 'towed': e['other'], 'from': e['t']-25, 'coupled': on, 'off': off, 'to': min(late, float(grid[gone.argmax()])) if gone.any() else late})      # over as soon as the two are properly apart again, at the latest 90 s later; a tower that broke down itself stands there until somebody fetches it
    for a in range(len(names)):
        for b in range(a+1, len(names)):
            d = np.hypot(*(xy[names[a]]-xy[names[b]]).T)
            for w in tows:
                if {w['tower'], w['towed']} == {names[a], names[b]}:
                    m = (grid >= w['from']) & (grid <= w['to']); w['smallest_gap_m'] = round(float(d[m].min())-2*RAD, 3) if m.any() else None; m = (grid >= (w['coupled'] or 1e9)) & (grid <= w['off']); w['axles_m'] = [round(float(d[m].min()), 3), round(float(d[m].max()), 3)] if m.any() else None; w['speed_max'] = round(float((np.hypot(*(xy[w['tower']][25:]-xy[w['tower']][:-25]).T)/.5)[m[25:]].max()), 3) if m.any() else None; w['towed_m'] = round(float(np.hypot(*np.diff(xy[w['towed']][m][::10], axis=0).T).sum()), 1) if m.any() else 0.0
                    d = np.where((grid >= w['from']) & (grid <= w['to']), 9, d)
            i = int(d.argmin())
            if pair['gap_m'] is None or d[i]-2*RAD < pair['gap_m']:
                pair = {'gap_m': round(float(d[i])-2*RAD, 3), 'centres_m': round(float(d[i]), 3), 'robots': [names[a], names[b]], 't': round(float(grid[i])-(ready or grid[0]), 1), 'at': place(*xy[names[a]][i])}
    inside = {k: np.array([gate_at(*p) or '' for p in v[::5]], object) for k, v in xy.items()}
    for w in tows:
        inside[w['towed']][(grid[::5] >= w['from']) & (grid[::5] <= w['to'])] = ''
    for g in ('GATE-A', 'GATE-B'):
        n = sum((v == g).astype(int) for v in inside.values()); gates[g] = {'most_robots_at_once': int(n.max()), 'passages': int(sum((np.diff((v == g).astype(int)) == 1).sum() for v in inside.values()))}
    step = 25; moving = sum((np.hypot(*(v[step:]-v[:-step]).T) > .05*step*.02).astype(int) for v in xy.values()); live = (grid[step:] >= (ready or 0)) & (grid[step:] <= (end or grid[-1])); moving = moving[live] if live.any() else moving
    ld = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(run+'/load.csv'))] if os.path.exists(run+'/load.csv') else []; ld = [r for r in ld if ready and ready <= r['t'] <= end] or ld; rtf = (ld[-1]['t']-ld[0]['t'])/(ld[-1]['wall']-ld[0]['wall']) if len(ld) > 1 else None
    res = {'robots_run': len(T), 'goals_reached': sum(v['ok'] for r in robots.values() for v in r['visits']), 'goals_attempted': sum(len(r['visits'])+r['unfinished_trips'] for r in robots.values()), 'driven_below_reserve_m': round(sum(r['driven_below_reserve_m'] for r in robots.values()), 3), 'driven_empty_m': round(sum(r['driven_empty_m'] for r in robots.values()), 3), 'lowest_pct': min(r['lowest_pct'] for r in robots.values()), 'tows': tows, 'contacts': len(hits), 'transit_clearance_m': min(r['transit_clearance_m'] for r in robots.values()),
           'closest_pair': pair, 'gates': gates, 'wrong_way_m': round(sum(r['wrong_way_m'] for r in robots.values()), 2), 'most_robots_moving': int(moving.max()), 'mean_robots_moving': round(float(moving.mean()), 2), 'share_of_time_two_or_more_move': round(float((moving > 1).mean()), 2),
           'simulated_s': round(end-ready, 1) if ready and end else None, 'wall_s': round((end-ready)/rtf, 1) if rtf and ready and end else None, 'real_time_factor': rtf and round(rtf, 3), 'peak_memory_mb': max((r['memory_mb'] for r in ld), default=None), 'lowest_free_memory_mb': min((r['free_mb'] for r in ld), default=None),
           'mean_cpu_percent': round(float(np.mean([r['cpu_percent'] for r in ld])), 1) if ld else None, 'faults': [f['robot']+': '+f['cause'] for f in faults], 'others_reading_truth': ref['other_listeners_on_truth'], 'limits': LIM, 'robots': robots}
    tiles = [float(apart(xy[k][(grid >= (ready or 0)+z['from_s']) & (grid <= (ready or 0)+z.get('until_s', 1e9))], z['box']).min()) for z in (scene.get('site') or {}).get('tiles', []) for k in names if ((grid >= (ready or 0)+z['from_s']) & (grid <= (ready or 0)+z.get('until_s', 1e9))).any()]; res['tile_m'] = round(min(tiles), 3) if tiles else None      # robot centre to a tile while it was broken
    res['dockings'] = docks = dockings(ev, scene.get('dock'), T); res['payload'], odd_loads = judge(run, ev, T, G, loads, want.get('lost', [])) if loads else (None, [])
    if loads:
        res['payload']['contacts_of_the_lost_load_with_its_robot'] = len(fell)
    if want.get('fleet_stop') and ready:                                         # the clock starts when the made-up fault happens, not when the hub hears of it
        t0 = ready+next(v['lost_at_s'] for v in scene['trouble'].values()); res['stopping'] = stop = {k: braking(q, t0) for k, q in T.items()}; slow = [k for k, b in stop.items() if b['s'] is None or b['s'] > STOP_S or b['m'] > STOP_M]
        res['stop'] = {'robots_moving': sum(b['moving'] for b in stop.values()), 'longest_s': max((b['s'] if b['s'] is not None else 1e9) for b in stop.values()), 'longest_m': max(b['m'] for b in stop.values()), 'limit_s': STOP_S, 'limit_m': STOP_M}
    why = [t for bad, t in ((bool(want.get('fleet_stop') and ready and (slow or res['stop']['robots_moving'] < 2)), 'the fleet did not stop in time, or fewer than two robots were moving'), (any(not v['ok'] for r in robots.values() for v in r['visits']) or any(r['unfinished_trips'] and k not in lost for k, r in robots.items()), 'a robot did not reach its goal'), (res['driven_below_reserve_m'] > .05, 'a robot drove with its battery below the reserve'), (any(w.get('smallest_gap_m') is not None and w['smallest_gap_m'] < .02 for w in tows), 'tower and towed robot touched'), (res['tile_m'] is not None and res['tile_m'] < LIM['transit_clearance_m'], 'a robot drove too close to a broken tile'), (res['contacts'] > LIM['contacts'], 'contact'), (res['transit_clearance_m'] < LIM['transit_clearance_m'], 'too close to a solid'), (pair['gap_m'] is not None and pair['gap_m'] < LIM['robot_gap_m'], 'robots too close together'),
                            (any(g['most_robots_at_once'] > 1 for g in gates.values()), 'two robots in one gate'), (res['wrong_way_m'] > .1, 'drove against a one-way lane'), (not end or end_of(ev).get('result') != 'ALL HOME' and not want.get('fleet_stop'), 'unfinished run'), (bool(res['others_reading_truth']), 'true poses were read by '+', '.join(res['others_reading_truth'])),
                            (min(r['contact_sensor_messages'] for r in robots.values()) < 100, 'a contact sensor was silent'), (max(r['top_speed'] for r in robots.values()) > 1.1, 'a robot jumped'), (bool(ready and end and holes(T, ref['contact_messages'], ready, end)), 'referee log incomplete'), (any(not d['ok'] for d in docks), 'a docking was not where the tote is')) if bad]+odd_loads
    rules, sums = audit(ev, sorted(T)); json.dump({'result': 'FAIL' if rules else 'PASS', 'broken_rules': rules, **sums}, open(run+'/audit.json', 'w'), indent=1); odd = outcome(ev, want); driving = list(why); why += [f'{len(rules)} auction rules broken: {rules[0]}'] if rules else []; why += odd
    res = {'result': 'FAIL' if why else 'PASS', 'why': why, 'scenario': scene['name'], 'policy': scene['policy'], 'safety': 'FAIL' if driving else 'PASS', 'auction_rules': 'FAIL' if rules else 'PASS', 'as_expected': not odd, 'work': work(ev, scene, {**res, 'run': run}, sums), **res}; json.dump(res, open(run+'/result.json', 'w'), indent=1); return res


def end_of(ev):
    return next((e for e in ev if e['event'] == 'END'), {})


def outcome(ev, want):
    """What did not come out as config/scenarios.yaml expected before the run?"""
    out = []; of = lambda *n: [e for e in ev if e['event'] in n]; ids = lambda n: sorted({e['task'] for e in of(n)}); known = ids('TASK')
    if want.get('fleet_stop'):
        return out if of('FAULT') and end_of(ev).get('result') == 'FAULT' else ['no fleet stop']
    if want.get('any'):                                                          # a random stream with trouble: what happens is the result, not a requirement
        return []
    rest = sorted(set(known)-set(want.get('FAILED', []))-set(want.get('CANCELLED', []))-set(want.get('UNREACHABLE', []))); mine = lambda n: sorted(set(ids(n)) & set(known))
    for name, exp, got in (('done', rest, mine('DONE')), ('failed', sorted(want.get('FAILED', [])), mine('FAILED')), ('cancelled', sorted(want.get('CANCELLED', [])), mine('CANCELLED')), ('faults', want.get('FAULT', 0), len(of('FAULT'))), ('disabled', want.get('DISABLED', 0), 0 if len(of('DISABLED')) == len(of('DROPPED')) == len(of('HEALTHY')) <= want.get('may_be_fetched', 0) else len(of('DISABLED')))):      # may_be_fetched: so many may break down on the way, if every one of them was towed to repair and drives again
        if exp != got:
            out.append(f'{name}: expected {exp}, got {got}')
    for k in ('requeued',):
        if set(want.get(k, []))-set(ids('REQUEUE')):
            out.append(f'not back in the queue: {want[k]}')
    for q in want.get('handover', []):
        w = [k for e in of('DONE') if e['task'] == q for k, _ in e['worked']]; own = [e['robot'] for e in of('OWNER') if e['task'] == q and e['why'] in ('award', 'handover')]
        if not any(e['task'] == q and e['why'] == 'handover' for e in of('OWNER')) or len(set(own)) < 2:
            out.append(f'{q} was not handed over; worked: {w}')
    count = {'helpers': sum(e['why'] == 'assist' for e in of('OWNER')) and sum('+H' not in e['task'] and bool(e.get('helper')) for e in of('SERVED')), 'reroutes': len(of('REROUTED')), 'hazards': sum(e['kind'] != 'robot' and e['state'] == 'active' for e in of('HAZARD')), 'recoveries': len(of('DROPPED')), 'reentries': len(of('HEALTHY')), 'refused_recoveries': len(of('ABANDONED')), 'docked': len(of('DOCKED')), 'dock_failed': len(of('DOCK FAILED')), 'dock_stopped': len(of('DOCK STOPPED')), 'dock_recovers': sum(e.get('recoveries', 0) for e in of('DOCKED')), 'taken': len(of('LOADED')), 'placed': len(of('PLACED')), 'handling_failed': len(of('HANDLING FAILED')), 'load_lost': len(of('LOAD LOST'))}
    out += [f'{k}: expected at least {want[k]}, got {n}' for k, n in count.items() if want.get(k, 0) > n]
    if 'winner' in want and of('AWARD'):
        a = of('AWARD')[0]; b = {e['robot']: e['distance_m'] for e in of('BID') if e['auction'] == a['auction']}; near = min(b, key=b.get) == a['robot']
        if near != (want['winner'] == 'nearest'):
            out.append(f"winner {a['robot']} is {'' if near else 'not '}the nearest robot")
    seen = {'battery_exclusion': any(e.get('code') == 'battery' for e in of('PASS')), 'recharge': bool(of('CHARGED')), 'nobody_free': bool(of('NOBODY')), 'withdrawn': bool(of('WITHDRAWN')), 'late_bids': bool(of('LATE')), 'overlap': overlap(ev), 'tow_broke': bool(of('TOW BROKE')), 'waits_for_clear': any(e['event'] == 'REQUEUE' for e in ev) and any(e['event'] == 'HAZARD' and e['state'] == 'cleared' and any(d['t'] > e['t'] for d in of('DONE')) for e in ev)}
    first = lambda k, *w: next((e['t'] for e in of(*w) if e['robot'] == k), None)
    for k in want.get('works_again', []):                                        # after its load has gone or its readings are back: a new award, and that task done by the same robot
        t = first(k, 'LOAD GONE', 'READING BACK'); won = [e['task'] for e in of('AWARD') if t and e['robot'] == k and e['t'] > t]; out += [] if any(e['robot'] == k and e['task'] in won for e in of('DONE')) else [f'{k} did no new task after its battery fault']
    for k in want.get('stays_out', []):
        t = first(k, 'EXTRA LOAD'); out += [] if t and not first(k, 'LOAD GONE') and not any(e['robot'] == k and e['t'] > t for e in of('AWARD')) else [f'{k}: a load that stays was forgotten']
    out += [f'{k}: {w} not seen {n} times' for key, w, n in (('comes_back', 'EXTRA LOAD', 2), ('needs_check', 'NEEDS CHECK', 1), ('no_reading', 'NO READING', 1), ('no_reading', 'READING BACK', 1)) for k in want.get(key, []) if sum(e['robot'] == k for e in of(w)) < n]
    return out+[f'did not happen: {k}' for k, v in seen.items() if want.get(k) and not v]


def overlap(ev):
    """Was a task announced while an earlier winner was busy, did that robot not bid, and did another robot win?"""
    busy = {}
    for e in ev:
        if e['event'] == 'START':
            busy[e['robot']] = e['task']
        elif e['event'] in ('HOME', 'FAULT'):
            busy.pop(e['robot'], None)
        elif e['event'] == 'AWARD' and busy and e['robot'] not in busy:
            bid = {b['robot'] for b in ev if b['event'] == 'BID' and b['auction'] == e['auction']}
            if bid and not bid & set(busy):
                return True
    return False


def work(ev, scene, res, sums):
    """Key figures of the work done. Times in simulated seconds; auction times in real milliseconds."""
    t0 = next((e['t'] for e in ev if e['event'] == 'READY'), 0); of = lambda n: [e for e in ev if e['event'] == n]; done = [e for e in of('DONE') if any(q['id'] == e['task'] for q in scene['tasks'])]; arrival = {q['id']: q['at'] for q in scene['tasks']}; due = {q['id']: q['due'] for q in scene['tasks'] if q['due']}; settled = [e['t']-t0 for e in ev if e['event'] in ('DONE', 'FAILED', 'CANCELLED') and e['task'] in {q['id'] for q in scene['tasks']}]; span = max(settled, default=0)
    first = {}; trips, busy, wait = [], {k: 0.0 for k in res['robots']}, {k: 0.0 for k in res['robots']}
    for a in of('ACCEPT'):                                                       # one entry per mission: what the bid promised and what came out
        k, q = a['robot'], a['task']; first.setdefault(q, a['t']); bid = next(b for b in reversed(ev[:ev.index(a)]) if b['event'] == 'BID' and b['robot'] == k and b['task'] == q); after = lambda n: next((e for e in ev if e['event'] == n and e['robot'] == k and e['task'] == q and e['t'] >= a['t']), None); there, home = after('ARRIVED'), after('HOME')
        end = home['t'] if home else next((e['t'] for e in ev if e['t'] >= a['t'] and (e['event'] in ('FAULT', 'ABORTED') and e['robot'] == k or e['event'] == 'REQUEUE' and e['task'] == q or e['event'] == 'END')), a['t']); busy[k] += end-a['t']
        waited = sum(e['waited_s'] for e in ev if e['event'] == 'GO' and e['robot'] == k and a['t'] <= e['t'] <= end); wait[k] += waited
        trips.append({'robot': k, 'task': q, 'kind': a.get('type', 'task'), 'home_pct': home and home.get('real_pct', home['pct']), 'worst_pct_promised': bid['raw']['worst_pct'], 'worst_waiting_promised_s': bid['raw']['worst_wait_s'], 'total': bid['total'], 'parts': bid['parts'], 'nearest': bid['distance_m'] <= min(b['distance_m'] for b in ev if b['event'] == 'BID' and b['auction'] == a['auction']), 'promised_s': bid['eta_s'], 'took_s': there and round(there['t']-a['t'], 1), 'waited_s': round(waited, 1), 'waiting_promised_s': round(bid['raw']['waiting_s'], 1),
                      'energy_kJ': home and round((bid['raw']['before_pct']-home.get('real_pct', home['pct']))/100*B['capacity_kJ'], 2), 'energy_promised_kJ': bid['raw']['energy_kJ']})
    took = [e['took_s'] for e in done]; award = [t-t0-arrival[q] for q, t in first.items() if q in arrival]; T = max(1.0, (end_of(ev).get('t', t0)-t0)); gap = [(x['took_s']-x['promised_s']) for x in trips if x['took_s']]
    ms = lambda a, b: [1e3*(next(e['wall'] for e in ev if e['event'] == b and e.get('auction') == o['auction'])-o['wall']) for o in of(a) if any(e['event'] == b and e.get('auction') == o['auction'] for e in ev) and 'wall' in o]; dec, conf = ms('ANNOUNCE', 'AWARD'), ms('ANNOUNCE', 'ACCEPT'); f = lambda x: {'median': round(float(np.median(x))), 'max': round(max(x))} if x else None
    return {'tasks': len(arrival), 'done': len(done), 'failed': sum(e['task'] in arrival for e in of('FAILED')), 'cancelled': sum(e['task'] in arrival for e in of('CANCELLED')), 'unreachable': sorted({e['task'] for e in of('UNREACHABLE')}-{e['task'] for e in of('DONE')}), 'handovers': sums['handovers'], 'helpers': sums['helpers'], 'recoveries': len(of('DROPPED')), 'reentries': len(of('HEALTHY')), 'disabled': len(of('DISABLED')), 'given_up_robots': len(of('ABANDONED')), 'reroutes': len(of('REROUTED')), 'lowest_home_pct': sums['lowest_home_pct'], 'with_deadline': len(due), 'late': sum(e['late'] for e in done), 'all_settled_s': round(span, 1), 'tasks_per_hour': round(3600*len(done)/span, 1) if span else None, 'completion_s': {'mean': round(float(np.mean(took)), 1), 'median': round(float(np.median(took)), 1), 'max': max(took)} if took else None,
            'wait_for_award_s': round(float(np.mean(award)), 1) if award else None, 'distance_m': round(sum(r['distance_m'] for r in res['robots'].values()), 1), 'floor_wait_s': round(sum(wait.values()), 1), 'energy_proxy_kJ': round(sum(x['energy_kJ'] or 0 for x in trips), 2), 'utilisation': {k: round(v/T, 3) for k, v in busy.items()}, 'trips_per_robot': {k: sum(x['robot'] == k for x in trips) for k in busy},
            'auctions': sums['auctions'], 'peer_auctions': sums['peer_auctions'], 'peer_messages': messages(res), 'bids': sums['bids'], 'decision_ms': f(dec), 'confirmed_ms': f(conf), 'battery_exclusions': sums['battery'], 'recharges': len(of('CHARGED')), 'back_in_queue': sums['requeued'], 'not_nearest_won': sum(not x['nearest'] for x in trips), **({'loads': handled(ev)} if scene.get('loads') else {}), 'arrival_later_than_promised_s': {'mean': round(float(np.mean(gap)), 1), 'worst': round(max(gap, key=abs), 1)} if gap else None, 'missions': trips}


def handled(ev):
    """Key figures of the loads: how often taken and set down, failures by reason, seconds per handling."""
    of = lambda n: [e for e in ev if e['event'] == n]; codes = [e['code'] for e in of('HANDLING FAILED')]; s = {n: [e['seconds'] for e in of(x)] for n, x in (('take', 'LOADED'), ('set', 'PLACED'))}
    return {'taken': len(s['take']), 'placed': len(s['set']), 'lost': len(of('LOAD LOST')), 'failed': {c: codes.count(c) for c in sorted(set(codes))}, 'seconds': {n: {'mean': round(float(np.mean(v)), 1), 'max': max(v)} for n, v in s.items() if v}}


def messages(res):
    """What went from robot to robot, counted from the robots' own notes."""
    import collections
    n = collections.Counter()
    for f in sorted(os.listdir(res['run'])):
        if f.startswith('peers_'):
            for ln in open(res['run']+'/'+f):
                m = json.loads(ln); n[m['how']] += 1; n[m['what']] += m['how'] == 'sent'
    return dict(n)


def braking(q, t0):
    """One robot's true t, x, y, yaw at 50 Hz: was it moving at t0, and how many seconds and metres until it stood still for good? None = never."""
    yaw = np.unwrap(q[:, 3]); a, b = q[:-5], q[5:]; dt = b[:, 0]-a[:, 0]; t = b[:, 0]; busy = (np.hypot(*(b-a)[:, 1:3].T)/dt > .02) | (abs(yaw[5:]-yaw[:-5])/dt > .05); on = t[busy & (t >= t0)]
    return {'moving': bool(busy[np.searchsorted(t, t0)]), 's': 0.0 if not len(on) else None if on[-1] > t[-1]-.1 else round(float(on[-1]-t0), 2), 'm': round(float(np.hypot(*np.diff(q[q[:, 0] >= t0][::5, 1:3], axis=0).T).sum()), 2)}


def holes(T, messages, start, end):
    """Robots whose 50 Hz log of true poses or contacts is not complete from start to end. What the referee did not see, it cannot judge."""
    out = []
    for k, q in T.items():
        t = np.r_[start, [a for a in q[:, 0] if start < a < end], end]
        if np.diff(t).max() > .2 or len(t) < .98*50*(end-start) or messages.get(k, 0) < .98*50*(end-start):
            out.append(k)
    return out


def show(r):
    w = r['work']; print(f"\n{'':4} {'bay':7}{'missions':>9}{'worst station error':>22}{'worst bay error':>19}{'contacts':>9}{'nearest solid in transit':>27}{'waits':>12}{'driven':>8}{'used':>6}"); f = lambda g: f"{g['error_m']:.3f} m {g['error_deg']:4.1f} deg" if 'error_m' in g else '-'
    for k, q in r['robots'].items():
        print(f"{k:4} {q['bay']:7}{q['trips']:>9}{f(q['at_station']):>22}{f(q['at_bay']):>19}{q['contacts']:>9}{q['transit_clearance_m']:>9.3f} m {q['closest_solid']:<16}{q['waits']:>3} / {q['waited_s']:>4.0f} s{q['distance_m']:>6.0f} m{100*w['utilisation'][k]:>5.0f}%")
    p = r['closest_pair']; print(f"\n{r['result']}{' ('+', '.join(r['why'])+')' if r['why'] else ''}: scenario {r['scenario']}, winner by {r['policy']}; tasks {w['done']} done, {w['failed']} failed, {w['cancelled']} cancelled, {w['late']} of {w['with_deadline']} deadlines missed; {w['auctions']} auctions ({w['peer_auctions']} between robots), rules {r['auction_rules']}")
    print(f"lowest battery {r['lowest_pct']} %, lowest at home {w['lowest_home_pct']} %, driven below the reserve {r['driven_below_reserve_m']} m; {w['handovers']} handovers, {w['helpers']} helpers, {w['reroutes']} exchanged routes, {w['disabled']} robots out of order, {w['recoveries']} towed to repair, {w['reentries']} back in service")
    for q in r['tows']:
        print(f"tow: {q['tower']} fetched {q['towed']}, towed {q['towed_m']} m at up to {q['speed_max']} m/s, axles {q['axles_m']} m apart, smallest gap between the bodies {q['smallest_gap_m']} m")
    print(f"driving {r['safety']}: goals {r['goals_reached']}/{r['goals_attempted']}, contacts {r['contacts']}, nearest solid {r['transit_clearance_m']} m from a robot centre (limit {LIM['transit_clearance_m']})"+(f", closest pair {'+'.join(p['robots'])} {p['gap_m']} m body to body (limit {LIM['robot_gap_m']})" if p['gap_m'] is not None else ''))
    if w['done']:
        print(f"task done after {w['completion_s']['mean']} s on average, {w['tasks_per_hour']} tasks per hour, {w['distance_m']} m driven, {w['floor_wait_s']} s waiting for floor, {w['energy_proxy_kJ']} kJ energy proxy, decision after {w['decision_ms']['median']} ms (longest {w['decision_ms']['max']} ms)")
    for d in r['dockings']:
        print(f"docking {'ok' if d['ok'] else 'NOT OK'}: {d['robot']} at {d['station']} for {d['task']}, true error {d.get('error_m')} m {d.get('error_deg')} deg (limits {DOCK['limits']['position_m']} m, {DOCK['limits']['heading_deg']} deg), its own estimate {d['own_error_m']} m {d['own_error_deg']} deg, {d['seconds']} s, {d['recoveries']} recoveries, try {d['attempt']}")
    for d in (r['payload'] or {}).get('moves', []):
        print(f"load {'ok' if d['ok'] else 'NOT OK'}: {d['load']} {d['what']} at {d['at']}, {d['t']:.1f} s:", ', '.join(f'{x} {d[x]}' for x in ('error_m', 'error_deg', 'slip_m', 'moved_m', 'tilt_deg', 'low_m', 'base_m', 'seconds') if x in d))
    if r['payload']:
        print(f"loads: {r['payload']['number_of_touches']} touches of load or fork with anything else; {w['loads']}")
    if 'stop' in r:
        q = r['stop']; print(f"fleet stop: {q['robots_moving']} robots were moving, the last one stood still after {q['longest_s']} s (limit {STOP_S}), the longest way was {q['longest_m']} m (limit {STOP_M})")
    print(f"up to {r['most_robots_moving']} robots moving at once, {r['simulated_s']} s simulated in {r['wall_s']} s, real-time factor {r['real_time_factor']}, peak memory {r['peak_memory_mb']} MB")


def selftest():
    import tempfile

    def fake(fault):
        """Two robots on their planned paths at 0.5 m/s, R03 60 s after R01, with one planted fault."""
        run = tempfile.mkdtemp(); ev, rows = [{'t': 5.0, 'event': 'READY', 'robot': ''}], []; raw = {'travel_s': 60, 'service_s': 6, 'home_s': 50, 'waiting_s': 0, 'error_m': .02, 'energy_kJ': 5, 'before_pct': 90, 'after_pct': 77, 'worst_pct': 70, 'worst_wait_s': 60}; parts = points(raw)
        for k, t0 in (('R01', 10.0), ('R03', 70.0)):
            c = CFG['robots'][k]; r = route(c['bay'], c['station']); xy, yaw = r.xy.copy(), r.yaw.copy()
            if fault == 'rail' and k == 'R03':
                near = abs(xy[:, 1]-5.65) < 1; xy[near, 0] -= .35*np.cos((xy[near, 1]-5.65)*math.pi/2)
            if fault == 'arrival' and k == 'R03':
                xy[r.station-20:r.station+20] += (.2, .2)
            i = np.arange(len(xy)); t = t0+i*.1+np.where(i > r.station, 6, 0)
            if fault == 'wrong way' and k == 'R01':
                xy = xy[::-1]
            if fault == 'gate' and k == 'R03':
                xy[:] = xy[int(np.argmin(np.hypot(*(xy-(8.4, 5.65)).T)))]
            if fault == 'jump' and k == 'R03':
                t[50:] = t0+5+(i[50:]-50)*.02
            rows += [(a, k, *p, 0, w, 0) for a, p, w in zip(t, xy, yaw)]; rows.append((t[r.station]+5.9, k, *xy[r.station], 0, yaw[r.station], 0)); rows += [(t[-1]+s, k, *xy[-1], 0, yaw[-1], 0) for s in np.arange(.1, 2, .1)]
            q = 'T'+k; n = int(k[1:]); at = float(t[r.station]); chain = [('TASK', '', -2, {'service_s': 5}), ('ANNOUNCE', '', -2, {'type': 'normal'}), ('BID', k, -1.8, {'total': sum(parts.values()), 'parts': parts, 'raw': raw, 'distance_m': 20, 'eta_s': 60, 'expires': t0}), ('PASS', 'R03' if k == 'R01' else 'R01', -1.8, {'code': 'busy', 'reason': ''}), ('AWARD', k, -1.7, {'policy': 'cost', 'station': c['station'], 'closed': []}), ('OWNER', k, -1.7, {'version': 1, 'was': None, 'left_s': 5, 'why': 'award'}), ('ACCEPT', k, -1.5, {'after_s': .5, 'version': 1}), ('START', k, 0, {'key': r.key, 'version': 1}), ('ARRIVED', k, at-t0, {'station': c['station'], 'service_s': 5, 'version': 1}), ('SERVED', k, at-t0+5, {'served_s': 5, 'version': 1}), ('DONE', k, at-t0+5, {'late': False, 'took_s': 60, 'worked': [[k, 5]]}), ('HOME', k, float(t[-1])-t0, {'pct': 77})]
            ev += [{'t': t0+dt, 'wall': t0+dt, 'event': e, 'robot': who, 'task': q, 'auction': n, **x} for e, who, dt, x in chain if not (fault == 'task not done' and k == 'R03' and e in ('SERVED', 'DONE'))]
        last = max(r[0] for r in rows)
        rows += [(s, k, *G[CFG['robots'][k]['bay']]['work'][:2], 0, -math.pi/2, 0) for k in ('R01', 'R03') for s in np.arange(5.0, 10.0 if k == 'R01' else 70.0, 1.0) if fault != 'gate' or k == 'R01']+[(s, 'R01', *G['CHG-01']['work'][:2], 0, -math.pi/2, 0) for s in np.arange(max(r[0] for r in rows if r[1] == 'R01')+.1, last, 1.0) if fault != 'wrong way']
        dense = []                                                                # the real log has 50 samples a second
        for k in ('R01', 'R03'):
            q = sorted(r for r in rows if r[1] == k); at = np.array([r[0] for r in q]); s = np.arange(5, last+.3, .02); j = np.clip(np.searchsorted(at, s, 'right')-1, 0, len(at)-1)
            dense += [(round(a, 3), k, x, y, 0, q[i][5], 0) for a, x, y, i in zip(s, np.interp(s, at, [r[2] for r in q]), np.interp(s, at, [r[3] for r in q]), j) if not (fault == 'log ends early' and a > last-2 or fault == 'hole in log' and 50 < a < 51)]
        rows = dense; rows.sort(); ev.append({'t': last, 'event': 'END', 'robot': '', 'result': 'ALL HOME'}); ev.sort(key=lambda e: e['t']); json.dump({'name': 'made up', 'policy': 'cost', 'expect': {}, 'tasks': [{'id': 'T'+k, 'at': 3, 'due': None} for k in ('R01', 'R03')]}, open(run+'/scenario.json', 'w')); open(run+'/events.jsonl', 'w').write('\n'.join(map(json.dumps, ev)))
        with open(run+'/truth.csv', 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['t', 'robot', 'x', 'y', 'z', 'yaw', 'speed']); w.writerows(rows)
        open(run+'/contacts.jsonl', 'w').write(json.dumps({'t': 20, 'robot': 'R01', 'a': 'R01::base::body_top', 'b': 'RAIL-1::link::c', 'depth_mm': 1})+'\n' if fault == 'contact' else '')
        json.dump({'contact_messages': {'R01': int(50*last), 'R03': 0 if fault == 'silent sensor' else int(50*last)}, 'other_listeners_on_truth': ['/R01/amcl'] if fault == 'cheating' else []}, open(run+'/referee.json', 'w')); return score(run)
    good = fake(None); print('no fault       ', good['result'], good['why'], 'clearance', good['transit_clearance_m'], 'pair', good['closest_pair']); assert good['result'] == 'PASS'
    s, c = next(iter(DOCK['stations'].items())); tote = c['tote']; a = math.radians(tote[2]); far = DOCK['supervisor']['standoff']; at = lambda dx, w: {'R01': np.array([[t, tote[0]-far*math.cos(a)+dx, tote[1]-far*math.sin(a), a+math.radians(w)] for t in np.arange(9, 12, .02)])}; e = [{'t': 10.0, 'event': 'DOCKED', 'robot': 'R01', 'task': 'T', 'station': s, 'attempt': 1}]; ok = lambda T, dock: dockings(e, dock, T)[0]['ok']
    assert ok(at(.02, 2), {s: tote}) and not ok(at(.06, 0), {s: tote}) and not ok(at(0, 6), {s: tote}) and not ok(at(0, 0), {s: None}), 'dockings()'      # good; too far off; turned too far; a docking at a tote that is not there
    t = np.arange(0, 8, .02); x = np.clip(t-2, 0, 1.2); run = lambda x, yaw: braking(np.c_[t, x, 0*t, (yaw+np.pi) % (2*np.pi)-np.pi], 2.0); b = run(np.where(t < 2, .6*t, 1.2+.6*x-.25*x*x), 0*t); assert b['moving'] and abs(b['s']-1.2) < .1 and abs(b['m']-.36) < .02, b      # brakes as configured; one that rolls on or keeps turning is caught
    assert run(.6*t, 0*t)['s'] is None and run(0*t, .7*t)['s'] is None and run(0*t, 0*t) == {'moving': False, 's': 0.0, 'm': 0.0}
    for fault, word in (('rail', 'solid'), ('arrival', 'did not reach'), ('task not done', 'done: expected'), ('wrong way', 'one-way'), ('gate', 'one gate'), ('contact', 'contact'), ('silent sensor', 'silent'), ('cheating', 'true poses'), ('jump', 'jumped'), ('log ends early', 'incomplete'), ('hole in log', 'incomplete')):
        r = fake(fault); print(f'{fault:15}', r['result'], r['why']); assert any(word in w for w in r['why']), fault


if __name__ == '__main__':
    if sys.argv[1] == '--selftest':
        selftest(); sys.exit()
    r = score(sys.argv[1]); show(r); sys.exit(r['result'] != 'PASS')
