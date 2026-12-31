#!/usr/bin/env python3
"""Planted cases for the corrections of Phase 6.1, with point robots and the real decision code. usage: test_fixes.py [OUTDIR]     PROCS (default 6)
Every case names what must happen. The logs go to OUTDIR (default results/offline/planted), so that each claim can be read there."""
import json
import math
import os
import sys

import sim
from market import task
from passed_over import waits
from routes import ROOT, route

UP = math.pi/2; ALL = {f'R0{k}': 80 for k in range(1, 9)}; broken = lambda n, lane, x, y, after=0.0, yaw=UP: {'id': f'FAULT-{n}', 'lane': lane, 'at': [x, y], 'yaw': yaw, 'after_s': after}; of = lambda ev, *names: [e for e in ev if e['event'] in names]
state = lambda ev, q: next((e['event'] for e in reversed(ev) if e.get('task') == q and e['event'] in ('DONE', 'FAILED', 'CANCELLED', 'UNREACHABLE', 'REOPENED')), 'OPEN')
jobs = lambda *a: [task(f'T{i+1:02}', *x[:2], **(x[2] if len(x) > 2 else {})) for i, x in enumerate(a)]; many = jobs(('QA-1', 2), ('RCV-1', 4), ('STO-C1W', 60), ('TRN-1', 90), ('PNP-1', 120), ('DSP-1', 150))
FACTS = '; '.join


def both_gates_for_good():
    """Two robots break down, one in each gate. Nobody can fetch them (nobody gets in front of them without driving the wrong way), nobody can leave the yard any more."""
    ev, wrong, s = sim.play(many, ALL, seed=1, site={'fault': [broken(1, 'GATE-A.F', 8.4, 5.6), broken(2, 'GATE-B.F', 12.8, 5.6)]}, limit=1500)
    stop = of(ev, 'DISABLED'); last = max(e['t'] for e in of(ev, 'FAULT') if 'fetched' in e['cause']); ends = {q['id']: state(ev, q['id']) for q in many}; shut = [e for e in of(ev, 'UNREACHABLE', 'FAILED') if e['t'] > last]
    assert not wrong, wrong; assert {e['place'] for e in stop} == {'GATE-A', 'GATE-B'}, stop; assert not of(ev, 'COUPLED'), 'nobody may tow here'; assert set(ends.values()) <= {'DONE', 'UNREACHABLE', 'FAILED'} and 'UNREACHABLE' in ends.values(), ends
    assert all(e.get('code') for e in of(ev, 'UNREACHABLE', 'FAILED')); at = {e['task']: e['t'] for e in of(ev, 'TASK')}; late = max(e['t']-max(last, at[e['task']]) for e in shut); assert late < 60, 'took too long to say so'
    return ev, f"broken down in both gates at {', '.join(str(round(e['t'])) for e in stop)} s, towing refused, tasks {ends}, each said at most {late:.0f} s after the task came in or, if that was later, after the last wreck was final, codes {sorted({e['code'] for e in shut})}"


def one_wreck_one_tile():
    """A robot breaks down in GATE-B, and a tile is broken in GATE-A until 330 s. Tasks may be closed meanwhile, but work has to go on after the repair."""
    tile = {'id': 'TILE-1', 'box': [8.2, 5.5, 8.6, 5.9], 'from_s': 40, 'until_s': 330}; ev, wrong, s = sim.play(many, ALL, seed=2, site={'fault': [broken(1, 'GATE-B.F', 12.8, 5.6)], 'tiles': [tile]}, clear=[{'id': 'TILE-1', 'at': 331}], limit=1500)
    ends = {q['id']: state(ev, q['id']) for q in many}; done = [e for e in of(ev, 'DONE') if e['task'] in ends]; shut = of(ev, 'UNREACHABLE'); again = of(ev, 'REOPENED'); given = [e for e in of(ev, 'FAULT') if 'no way' in e['cause']]
    assert not wrong, wrong; assert any(e['t'] > 331 for e in done), 'no work after the repair'; assert not [e for e in given if e['t'] < 331+30], given; assert not shut or again
    return ev, f"way out of the yard closed by a wreck and a tile; {len(shut)} times a task was closed ({sorted({e['code'] for e in shut})}), {len(again)} opened again after the repair at 331 s, {sum(e['t'] > 331 for e in done)} tasks done after it, ends {ends}, robots given up for want of a road: {len(given)}"


def yard_open_again():
    """Both gates closed by tiles until 300 s: nothing is broken for good."""
    tiles = [{'id': 'TILE-1', 'box': [8.2, 5.5, 8.6, 5.9], 'from_s': 0, 'until_s': 300}, {'id': 'TILE-2', 'box': [12.6, 5.5, 13.0, 5.9], 'from_s': 0, 'until_s': 300}]; ev, wrong, s = sim.play(many, ALL, seed=3, site={'tiles': tiles}, clear=[{'id': 'TILE-1', 'at': 301}, {'id': 'TILE-2', 'at': 301}], limit=1500)
    ends = {q['id']: state(ev, q['id']) for q in many}; assert not wrong, wrong; assert set(ends.values()) == {'DONE'}, ends; assert not of(ev, 'FAULT'), of(ev, 'FAULT'); return ev, f"both gates closed by tiles, repaired at 301 s: {len(of(ev, 'UNREACHABLE'))} times closed with code {sorted({e['code'] for e in of(ev, 'UNREACHABLE')})}, {len(of(ev, 'REOPENED'))} opened again, all 6 tasks done by {max(e['t'] for e in of(ev, 'DONE')):.0f} s, no robot given up"


def no_partner():
    """A job for two, but none of the three robots here (R02, R03, R05) can lift, so none can be the second one."""
    q = jobs(('QA-1', 2, {'pair': 'QA-2', 'needs': 'lift', 'joint_s': 10.0}), ('RCV-1', 4), ('STO-C1W', 6), ('PNP-1', 60)); ev, wrong, s = sim.play(q, {k: 80 for k in ('R02', 'R03', 'R05')}, seed=4, limit=1500)
    end = next(e for e in of(ev, 'UNREACHABLE', 'FAILED') if e['task'] == 'T01'); assert not wrong, wrong; assert end['code'] == 'NO PARTNER'; assert all(state(ev, x) == 'DONE' for x in ('T02', 'T03', 'T04')); assert not [e for e in of(ev, 'AWARD') if e['task'] == 'T01'], 'nobody may be sent out for it'
    return ev, f"job for two without a second robot: nobody sent out, closed at {end['t']:.0f} s as {end['event']} ({end['code']}), the other three tasks done"


def partner_empty():
    """The only helper is charging at first (30 %): the job waits, with longer and longer pauses, and is done once the helper can."""
    q = jobs(('QA-1', 2, {'pair': 'QA-2', 'needs': 'lift', 'joint_s': 10.0}), ('RCV-1', 4), ('PNP-1', 60)); ev, wrong, s = sim.play(q, {'R02': 80, 'R03': 80, 'R04': 25}, seed=5, limit=1500); go = next(e['t'] for e in of(ev, 'AWARD') if e['task'] == 'T01')
    assert not wrong, wrong; assert all(state(ev, x['id']) == 'DONE' for x in q); assert not [e for e in of(ev, 'CANNOT') if e['task'] == 'T01'], 'sent out in vain'; return ev, f"only helper too low on battery at first: job for two awarded at {go:.0f} s, when the helper could come, and done; nobody drove out in vain"


def cancelled_while_asking():
    """The task is cancelled while its owner is asking for a helper: the end of that auction has to be in the log."""
    make = lambda cancel: jobs(('QA-1', 2, {'pair': 'QA-2', 'needs': 'lift', 'joint_s': 10.0, 'cancel': cancel}), ('RCV-1', 4)); bots = {'R01': 80, 'R02': 80, 'R03': 80, 'R04': 80}; when = next(e['t'] for e in of(sim.play(make(None), bots, seed=6)[0], 'ANNOUNCE') if e['type'] == 'assist'); hits = 0
    for k in range(-2, 13):                                                     # up to 0.6 s later: the hub may have made the helper owner while the cancellation was on its way
        ev, wrong, s = sim.play(make(round(when+k*.05, 2)), bots, seed=6); assert not wrong, (k, wrong); end = next(e for e in ev if e['event'] == 'CANCELLED' and e['task'] == 'T01')
        assert not [e for e in ev[ev.index(end)+1:] if str(e.get('task')).startswith('T01+') and e['event'] in ('BID', 'PASS', 'AWARD', 'OWNER')], (k, 'helper chosen for a cancelled task')
        if shut := [e for e in of(ev, 'CLOSED') if e['type'] == 'assist']:
            hits += 1; keep = ev, f"cancelled at {when+k*.05:.2f} s in the middle of the helper auction of {when:.2f} s: end of auction {shut[0]['auction']} logged at {shut[0]['t']:.2f} s"
    assert hits, 'never hit the auction'; return keep[0], keep[1]+f' ({hits} of 15 tries hit the auction, every log complete)'


def to_the_repair_bay():
    """An extra load of 109 W starts while a robot works far away (mixed_617, winner by cost). Phase 6: it stopped in GATE-B, two robots were given up, 8 of 12 tasks done."""
    import cases
    r, ev = cases.one('mixed_617:cost'); assert not r['broken_rules'] and all(q['end'] == 'DONE' for q in r['tasks'].values()) and not r['stopped'] and not r['out'], r; z = next(e for e in of(ev, 'SHELTER')); home = next(e for e in of(ev, 'HOME') if e['robot'] == z['robot'] and e['t'] > z['t']); return ev, f"mixed_617 cost: {z['robot']} turns off to {z['place']} with {z['pct']} %, home at {home['t']:.0f} s with {home['pct']} %; 12 of 12 tasks, nobody out of order"


def no_stop_in_a_crossing():
    """mixed_633, winner by cost: 134 W. Phase 6: stopped in crossing J-SW, 7 of 12 tasks, one never settled."""
    import cases
    r, ev = cases.one('mixed_633:cost'); assert not r['broken_rules'] and all(q['end'] == 'DONE' for q in r['tasks'].values()), r; low = [x for x in r['stopped'] if 'battery' in x[3]]; assert not [x for x in low if x[2].startswith(('GATE', 'J-'))], low; return ev, f"mixed_633 cost: 12 of 12 tasks; stopped for battery: {low}; brought back: {r['healthy']}"


def ready_robot_gets_out():
    """mixed_607: a robot that is ready is not passed over for minutes. Phase 6: up to 229 s."""
    import cases
    text = []; kept = []
    for p in ('cost', 'nearest'):
        r, ev = cases.one('mixed_607:'+p); w = waits(ev); kept += [ev]; assert not r['broken_rules'] and all(q['end'] == 'DONE' for q in r['tasks'].values()), r; text.append(f"{p}: longest {w[0][0] if w else 0} s ({w[0][1] if w else '-'}), bids that fell {sum(x[3] for x in w)}")
    return kept[0], 'mixed_607 passed over in front of its own bay: '+'; '.join(text)


def held_back_robots_stay():
    """A robot that a rule holds back (danger ahead, tower still in front of the repair bay) gets no new floor. A first version of the D14 change gave it some: in mixed_622 and mixed_639 the repaired robot drove into its tower."""
    import cases
    from market import HUB, Hub
    text = []
    for n in ('mixed_622:cost', 'mixed_639:nearest'):
        r, ev = cases.one(n); assert not r['broken_rules'] and all(q['end'] == 'DONE' for q in r['tasks'].values()), r['broken_rules']; text.append(f"{n.replace(':', ' ')}: {len(of(ev, 'HEALTHY'))} repaired, tower and towed robot never too close")
    asked = []; h = Hub(['R01', 'R02'], jobs(('QA-1', 0)), 'cost', lambda m: None, lambda *a, **k: None); h.floor._put('R01', route('CHG-01', 'QA-1', ()), 0, 0); h.bots['R01'].update(state='BUSY', n=1, i=0, since=0.0); h.danger = lambda *a: 'R02'; was = h.floor.advance; h.floor.advance = lambda k, i, may=True: (asked.append(may), was(k, i, may))[1]; h.t0 = 0.0; h.grant(1.0); assert asked == [False] and h.floor.auth['R01'] == 0, (asked, h.floor.auth); h.danger = lambda *a: None; h.grant(1.1); assert asked[-1] is True and h.floor.auth['R01'] > 0
    return ev, '; '.join(text)+'; danger ahead: no new floor, danger gone: floor at once'


def noisy_meter():
    """Whole runs with a noisy meter: no false alarm, and a real load is still found."""
    q = jobs(('QA-1', 2), ('RCV-1', 4), ('STO-C1W', 60), ('PNP-1', 120)); text = []
    for W in (5.0, 10.0):
        ev, wrong, s = sim.play(q, ALL, seed=7, noise=W); assert not wrong and not of(ev, 'EXTRA LOAD'), (W, wrong, of(ev, 'EXTRA LOAD')); ev, wrong, s = sim.play(q, ALL, seed=7, noise=W, drain={'R02': {'from_s': 50, 'until_s': 110, 'W': 90}, 'R04': {'from_s': 50, 'until_s': 110, 'W': 90}}); seen = of(ev, 'EXTRA LOAD'); gone = of(ev, 'LOAD GONE'); assert not wrong and len(seen) == 2 and len(gone) == 2, (W, wrong, seen, gone); text.append(f"{W:.0f} W: no false alarm in {s['end_s']:.0f} s with 8 robots, 90 W seen after {max(e['t'] for e in seen)-50:.1f} s, gone after {max(e['t'] for e in gone)-110:.0f} s")
    return ev, 'noise in the whole run: '+'; '.join(text)


def names_the_wreck():
    """Who closes the way: a tile is something else than a wreck, and an unrelated wreck is not to blame."""
    from market import Agent
    a = Agent('R03', 80, lambda m: None, lambda *x: None, lambda: None); a.t = 0.0; box = lambda x, y, r: [x-r, y-r, x+r, y+r]; wreck = lambda k, x, y: (a.hazards.merge({'id': 'BOT-'+k, 'version': 1, 'state': 'active', 'kind': 'robot', 'box': box(x, y, .283), 'expires': 900}), a.net['wrecks'].append({'robot': k, 'key': ['CHG-01', None, [x, y, 90]], 'from': 0, 'to': 0})); go = lambda c: route('CHG-03', 'QA-1', c); a.net = {'traffic': [], 'wrecks': [], 'closed': []}
    wreck('R02', 24.0, 13.45); assert a.around(go) is not None; a.hazards.merge({'id': 'TILE-1', 'version': 1, 'state': 'active', 'kind': 'broken tile', 'box': box(8.4, 5.7, .2), 'expires': 900}); a.hazards.merge({'id': 'TILE-2', 'version': 1, 'state': 'active', 'kind': 'broken tile', 'box': box(12.8, 5.7, .2), 'expires': 900})
    assert a.around(go) is None; one = a.closed_by(go); assert one[0] == 'closed' and {'TILE-1', 'TILE-2'} <= set(one[1]), one; del a.hazards['TILE-2']; wreck('R06', 12.8, 5.6); two = a.closed_by(go); assert two[0] == 'closed' and {'TILE-1', 'R06'} <= set(two[1]), two; wreck('R04', 8.4, 5.6); three = a.closed_by(go); assert three[0] == 'wreck' and set(three[1]) == {'R04', 'R06'}, three; return [], f'gates closed by two tiles: {one}; by a tile and a wreck: {two}; by two wrecks, a third one elsewhere: {three}'


def tow_keeps_its_distance():
    """mixed_713, nearest: R03 towed R01 round the U-turn at the west end of the yard (two lanes 1.3 m apart) and the axles came to 0.61 m, 4 cm between the bodies. Also every place in the yard, for every bay:
    either a tow keeps 0.62 m between the axles and passes the broken robot at 0.90 m or more, or it is refused with a reason. Before, a tower from CHG-02 could be sent straight through a robot on APR-1.F, and one from CHG-03 drove 3 m against that lane."""
    import numpy as np
    import cases
    from routes import AXLES, LANES, refusal
    from test_anywhere import check
    from test_routes import BAYS
    good, no, low = 0, 0, 9.0; text = []
    for ln in ('APR-1.R', 'APR-1.F', 'APR-2.R', 'APR-2.F'):
        a, b = LANES[ln]; u = (b-a)/np.hypot(*(b-a))
        for bay in BAYS:
            for s in np.arange(.1, np.hypot(*(b-a)), .25):
                p = a+s*u; spot = ('TOW', round(float(p[0]), 3), round(float(p[1]), 3), round(math.atan2(u[1], u[0]), 3)); r = route(bay, spot, ())
                if r is None:
                    assert refusal(bay, spot); no += 1; continue
                f = check(r, spot); assert not f[0], (bay, spot, f[0]); good += 1; low = min(low, f[3])
    assert good > 200 and low >= AXLES-.08, (good, low)
    for n in ('mixed_713:nearest', 'mixed_713:cost'):
        r, ev = cases.one(n); assert not r['broken_rules'] and all(q['end'] == 'DONE' for q in r['tasks'].values()), (r['broken_rules'], r['tasks']); text.append(f"{n.replace(':', ' ')}: {len(of(ev, 'COUPLED'))} towed, {len(r['tasks'])} of {len(r['tasks'])} tasks done, no rule broken")
    return ev, f'{good} tows out of the yard, {no} refused: axles never closer than {low:.3f} m, broken robot never passed closer than 0.90 m; '+'; '.join(text)


def bay_kept_for_the_tow():
    """yard_tow: R01 breaks down in the yard and closes R02's way home. R02 must not wait in the repair bay, where R01 has to be brought: before, every tow was refused and both robots were given up."""
    import scenarios
    text = []
    for seed in (1, 2, 3):
        c = scenarios.load('yard_tow'); ev, wrong, s = sim.play(c['tasks'], c['battery'], 'cost', c['closed'], seed=seed, site=c['site'], limit=c['limit_s']); assert not wrong, wrong; assert not of(ev, 'FAULT'), of(ev, 'FAULT'); assert s['done'] == len(c['tasks']) and len(of(ev, 'COUPLED')) == len(of(ev, 'HEALTHY')) == 1, s
        text.append(f"{of(ev, 'COUPLED')[0]['t']-of(ev, 'DISABLED')[0]['t']:.0f} s")
    return ev, f"robot broken down in the yard, another one shut out: fetched after {', '.join(text)}, repaired, all tasks done, nobody given up"


def nothing_waits_for_ever():
    """mixed_508, nearest: R06 was shut out for good while it waited in the repair bay, but the hub had missed that and the run never ended. random 1051: a task that every robot refuses for its battery, though it is full,
    was offered 276 times. The third part is made up: the same with a load that ends, then the task has to be opened again and done."""
    import cases
    r, ev = cases.one('mixed_508:nearest'); assert not r['broken_rules'] and all(q['end'] == 'DONE' for q in r['tasks'].values()), r; out = of(ev, 'FAULT', 'HEALTHY')[-1]
    r, ev = cases.one('random_1051'); assert not r['broken_rules'] and all(q['end'] == 'DONE' for q in r['tasks'].values()), r; n = sum(e['task'] == 'T04' for e in of(ev, 'ANNOUNCE'))
    ev, wrong, s = sim.play(jobs(('DSP-2', 60), ('QA-1', 900)), {'R01': 80}, seed=8, drain={'R01': {'from_s': 5, 'until_s': 600, 'W': 160}}, limit=2000); a, b = (next(e['t'] for e in of(ev, x) if e['task'] == 'T01') for x in ('UNREACHABLE', 'REOPENED'))
    assert not wrong, wrong; assert state(ev, 'T01') == state(ev, 'T02') == 'DONE'; assert a < 600 <= b; assert of(ev, 'UNREACHABLE')[0]['code'] == 'BATTERY'
    return ev, f"mixed_508 nearest: {out['robot']} {'given up with the right reason' if out['event'] == 'FAULT' else 'fetched and healthy, nobody shut out any more'} at {out['t']:.0f} s, 12 of 12 tasks; random 1051: 7 of 7 tasks done, T04 after {n} offers (before: 276, never done), because the stopped robot is fetched now; load until 600 s: task closed with code BATTERY at {a:.0f} s, opened again at {b:.0f} s, done"


def fetched_from_the_shelter():
    """Native drain_kinds, seed 1, 27 December: R03 emptied its battery in the shelter RCV-1 and stood there at (4.053, 11.198, 3.141), facing the station. Four auctions, every robot: 'not straight on a lane'; both robot and pad were lost for good.
    Now every bay has a way to it, and in a whole run the robot is pulled out at its back, repaired, and does another task."""
    from routes import refusal
    from test_anywhere import check
    from test_routes import BAYS
    spot = ('TOW', 4.053, 11.198, 3.141); no = {b: refusal(b, spot) for b in BAYS}; assert not any(no.values()), no; back = [check(route(b, spot, ()), spot) for b in BAYS]; assert not any(c[0] for c in back) and all(c[6] for c in back), back
    ev, wrong, s = sim.play(jobs(('RCV-1', 2, {'service_s': 20.0}), ('QA-1', 400), ('DSP-1', 402), ('TRN-1', 404)), {k: 80 for k in ('R03', 'R05', 'R08')}, seed=1, site={'fault': [{'id': 'FAULT-1', 'served_s': 5, 'task': 'T01'}]}, limit=1500); k = of(ev, 'DISABLED')[0]['robot']; well = of(ev, 'HEALTHY')
    assert not wrong, wrong; assert s['done'] == 4 and len(well) == 1 and well[0]['robot'] == k and not of(ev, 'FAULT'), s; again = [e['task'] for e in of(ev, 'DONE') if e['robot'] == k and e['t'] > well[0]['t']]; assert again, 'the repaired robot has to work again'
    return ev, f"the pose of the native run: all {len(BAYS)} bays can fetch it, at its back; whole run: {k} fetched {of(ev, 'COUPLED')[0]['t']-of(ev, 'DISABLED')[0]['t']:.0f} s after its breakdown, healthy at {well[0]['t']:.0f} s, then does {', '.join(again)}"


def three_breakdowns():
    """Scenario `anywhere`: at a station, sideways at a rack in a one-way aisle, in the middle of a turn. The second and third overlap: two tows at once met in front of the repair bay and nobody could give way; now one after the other."""
    import scenarios
    text = []
    for seed in (1, 2, 3):
        c = scenarios.load('anywhere'); ev, wrong, s = sim.play(c['tasks'], c['battery'], 'cost', c['closed'], seed=seed, site=c['site'], limit=c['limit_s']); assert not wrong, wrong; assert s['done'] == len(c['tasks']) and len(of(ev, 'COUPLED')) == len(of(ev, 'HEALTHY')) == 3 and not of(ev, 'FAULT'), s
        text.append(f"{s['end_s']:.0f} s")
    return ev, f"3 seeds: 3 of 3 robots fetched and healthy each time, 13 of 13 tasks, nobody given up; end after {', '.join(text)}"


def broken_twice():
    """A robot that has been repaired breaks down again and is fetched again."""
    ev, wrong, s = sim.play(jobs(('RCV-1', 2), ('QA-1', 300), ('DSP-1', 302), ('TRN-1', 304), ('RCV-3', 306)), {k: 80 for k in ('R02', 'R05', 'R08')}, seed=2, site={'fault': [{'id': 'FAULT-1', 'served_s': 3, 'task': 'T01'}]}, limit=2000); k = of(ev, 'DISABLED')[0]['robot']
    ev, wrong, s = sim.play(jobs(('RCV-1', 2), ('QA-1', 300), ('DSP-1', 302), ('TRN-1', 304), ('RCV-3', 306)), {k: 80 for k in ('R02', 'R05', 'R08')}, seed=2, site={'fault': [{'id': 'FAULT-1', 'served_s': 3, 'task': 'T01'}, {'id': 'FAULT-2', 'robot': k, 'oblique': True, 'after_s': 290}]}, limit=2000)
    assert not wrong, wrong; assert [e['robot'] for e in of(ev, 'DISABLED')] == [k, k] == [e['robot'] for e in of(ev, 'HEALTHY')] and s['done'] == 5 and not of(ev, 'FAULT'), (of(ev, 'DISABLED'), of(ev, 'HEALTHY'), s); return ev, f"{k} breaks down at {' and '.join(str(round(e['t'])) for e in of(ev, 'DISABLED'))} s, healthy again at {' and '.join(str(round(e['t'])) for e in of(ev, 'HEALTHY'))} s, 5 of 5 tasks"


def tower_breaks_down():
    """Native `anywhere`, seed 1, 27 December, first try: the tower itself stopped for good after 2 m. Its drawbar stayed closed, the robot behind it counted as in tow for ever, and every other recovery was refused because the bay was taken.
    The tower has to let go. Where there is room both are fetched, one after the other; where two wrecks close a lane a person is asked for, and no task waits for ever (NO WAY OUT)."""
    pct = {k: 80 for k in ('R02', 'R05', 'R07', 'R08', 'R04')}; text = []
    for station, after, both in (('DSP-1', 6, True), ('TRN-1', 6, True), ('RCV-1', 20, False), ('STO-B1W', 20, False)):
        q = jobs((station, 2), ('QA-1', 700), ('RCV-3', 702)); first = {'id': 'FAULT-1', 'served_s': 3, 'task': 'T01'}; ev, _, _ = sim.play(q, pct, seed=1, site={'fault': [first]}, limit=2400); a = of(ev, 'COUPLED')[0]; t0 = of(ev, 'READY')[0]['t']
        ev, wrong, s = sim.play(q, pct, seed=1, site={'fault': [first, {'id': 'FAULT-2', 'any': True, 'robot': a['robot'], 'after_s': a['t']-t0+after}]}, limit=2400); two = {a['robot'], a['other']}; down = of(ev, 'DISABLED'); end = {e['robot']: e['event'] for e in of(ev, 'HEALTHY', 'ABANDONED') if e['robot'] in two}
        assert not wrong, (station, wrong); assert [e['robot'] for e in down[:2]] == [a['other'], a['robot']] and end == dict.fromkeys(two, 'HEALTHY' if both else 'ABANDONED'), (station, end); assert all(state(ev, x['id']) in ('DONE', 'UNREACHABLE') for x in q) and s['end_s'] < 1300, (station, s); assert not both or s['done'] == 3, s
        text.append(f"{station}: {'both healthy again' if both else 'a person asked for, both'}, {s['done']} of 3 tasks")
    return ev, 'tower fails after coupling. '+'; '.join(text)


def not_fetched_for_ever():
    """Random 3335, fresh on 27 December: R05 had a load that stays. The repair bay let it go with 45 %, it stopped 14 s later, was fetched, let go with 45 %, eleven times until the time limit. Now who was fetched for its battery leaves full;
    and with a load that empties even a full battery on the way home a person is asked for after three rounds."""
    import cases
    r, ev = cases.one('random_3335'); assert not r['broken_rules'] and not r['out'] and r['end_s'] < 900, r; k = of(ev, 'REPAIR'); assert len(k) == 1, k
    pct = {k: 80 for k in ('R02', 'R05', 'R07', 'R08')}; q = jobs(('DSP-1', 2), ('QA-1', 5)); ev, _, _ = sim.play(q, pct, seed=1, limit=3000); k = of(ev, 'AWARD')[0]['robot']; text = []
    for W, rounds in ((300, 1), (600, 3), (1500, 3)):
        ev, wrong, s = sim.play(q, pct, seed=1, drain={k: {'from_s': 60, 'W': W}}, limit=3000); a = of(ev, 'ABANDONED'); assert not wrong and s['done'] == 2, (W, wrong, s); assert len(of(ev, 'REPAIR')) == rounds and [(e['robot'], e['needs']) for e in a] == [(k, 'PERSON')]*(rounds == 3), (W, a)
        text.append(f"{W} W for good: {'home after one repair' if rounds == 1 else 'fetched 3 times, then a person is asked for'}, end at {s['end_s']:.0f} s")
    return ev, f"random 3335: repaired once, everybody home at {r['end_s']:.0f} s (before: 11 rounds, never ended); "+'; '.join(text)


def repair_bay_is_left():
    """Random 626 and 655, fresh on 27 December. 626: the way out was blocked when R04 had been repaired; it gave the trip back like a robot that is still in its own bay, the hub took it for home, and another robot was towed onto the pad on which it stood (0.00 m).
    655: R01 sheltered at the charger of the repair bay with a load too high for any battery, and stayed there for ever (so did the code of 08:23)."""
    import cases
    from market import Agent, Mission
    nothing = lambda *a, **k: None; a = Agent('R04', 80, nothing, nothing, nothing); a.t = 100.0; a.pose = (19.9, 3.3, 0.0); kept = {}      # 626 itself: just repaired, still on the pad, and the way out is blocked. A robot in its own bay gives its trip back then, this one must not
    for kind in ('reentry', 'task'):
        a.m = Mission(1, kind, {'task': 'X'}, route('CHG-04', 'REPAIR' if kind == 'reentry' else 'DSP-1'), 90.0); a.state = 'CHECK' if kind == 'reentry' else 'RESERVED'; a.hits = lambda *x: a.m.r.last-5; a.heed(100.0); kept[kind] = a.m is not None
    assert kept == {'reentry': True, 'task': False}, kept
    r, ev = cases.one('random_626'); down = len(of(ev, 'DISABLED')); assert not r['broken_rules'] and not of(ev, 'FAULT') and len(of(ev, 'HEALTHY')) == down >= 2 and r['closest_m'] > 1, r      # until 27 December 18:03 there were 3: the third one ran down in a shelter, and now leaves in time
    q, ez = cases.one('random_655'); a = of(ez, 'ABANDONED'); assert not q['broken_rules'] and q['end_s'] < 600 and [(e['robot'], e['needs']) for e in a] == [('R01', 'PERSON')], q
    return ev, f"alone: a repaired robot with a blocked way out keeps its trip; random 626: {down} of {down} robots repaired, no two robots closer than {r['closest_m']} m, end at {r['end_s']:.0f} s; random 655: R01 asks for a person at {a[0]['t']:.0f} s, end at {q['end_s']:.0f} s (before: never)"


def the_way_home_is_no_job():
    """Random 743 exposed a repaired robot trying to relinquish its private return trip.
    Exercise that exact battery-forecast branch using a real repair-to-dock route,
    independently of the earlier traffic failure that used to lead to the state.
    Then replay the original random stream with *all* traffic safety rules active.
    The historical stress replay with the tow rule artificially disabled is kept
    separately as diagnostic evidence, not silently counted as a pass."""
    import cases
    from market import Agent, Mission, B, E
    # A returned robot has no transferable task. At 25% it cannot get back
    # above reserve, and must preserve its mission and seek a shelter, not
    # send GIVES UP to a nonexistent partner or abort from outside its bay.
    for blind in (False, True):
        out = []
        a = Agent('R05', 25, out.append, lambda *x: None, lambda: None)
        r = route(a.bay, 'REPAIR', ())
        m = a.m = Mission(1, 'reentry', {'task': 'REC-R05-1'}, r, 100.0)
        a.state, a.t, m.i, m.end, a.leave_by = 'RETURNING', 100.0, 4, 20, 999.0
        if blind:
            a.load.blind = 60.0
            assert a.load.lost
        bare = a.at_home(0)
        likely = a.reach(r, r.last, sum(a.waits(r)))-100*E['margin_kJ']/B['capacity_kJ']
        assert bare < B['reserve_pct'] and likely < B['reserve_pct'] and a.pct > B['reserve_pct'], (bare, likely, a.pct)
        assert m.left and m.finished and m.other is None and not m.cancelled
        a.look_ahead(101.0); a.look_ahead(102.0)
        said = [e.get('event', e['type']) for e in out]
        assert a.m is m and a.state == 'RETURNING' and not m.cancelled and not m.frozen and not a.req and a.leave_by is None, (blind, said, a.state, a.m)
        assert a.short == 2 and a.want['goal'] == 'shelter' and said == ['SHORT'], (blind, bare, likely, said, a.want)
    # Opposite control: the battery-short *outbound task* must still be
    # transferred. This excludes passing by disabling the forecast altogether.
    out = []
    a = Agent('R05', 25, out.append, lambda *x: None, lambda: None)
    r = route(a.bay, 'RCV-1', ())
    m = a.m = Mission(1, 'task', {'task': 'T01', 'station': 'RCV-1', 'version': 1, 'left_s': 90}, r, 100.0)
    a.state, a.t, m.i, m.end = 'RESERVED', 100.0, 4, 20
    assert a.at_home(0) < B['reserve_pct'] and not m.finished and not m.left
    a.look_ahead(101.0); a.look_ahead(102.0)
    assert a.m is m and m.frozen and a.req and a.req['kind'] == 'handover' and a.req['job']['task'] == 'T01', out
    # Full end-to-end control; no monkeypatch of Traffic or planner.
    r, ev = cases.one('random_743')
    assert not r['broken_rules'] and all(q['end'] in ('DONE', 'CANCELLED') for q in r['tasks'].values()), r
    repaired = {e['robot'] for e in of(ev, 'REPAIR')}
    assert repaired and len(of(ev, 'DISABLED')) == len(of(ev, 'HEALTHY')), r
    for k in repaired:
        start = next(e['t'] for e in of(ev, 'REPAIR') if e['robot'] == k)
        arrived = next(e['t'] for e in of(ev, 'HOME') if e['robot'] == k and e['kind'] == 'reentry' and e['t'] > start)
        assert not [e for e in ev if e['robot'] == k and e['event'] in ('GIVES UP', 'ABORTED') and start < e['t'] <= arrived], r
    return ev, f"real low-reserve repair route: both normal meter and missing-meter forecasts preserve the private trip and request shelter; ordinary task still requests handover. All traffic rules active: random 743 {len(repaired)} robot(s) repaired and home, all tasks settled at {r['end_s']:.1f} s, no broken rule"



def a_tow_opens_the_road():
    """Random 743: R01 stopped at APR-1; R04 waited at APR-2, on the way of the tow, only because of R01. The hub refused all 123 offers to fetch R01 ("could block others for good"), four more robots ran down to their reserve, and the run did not end within 3000 s.
    First the rule alone, with the places from the log. At 146 s R04 was still behind the next hold line of the tow: allowed now. At 172 s it stood at APR-2, 1.3 m from the way of the tow, and cannot leave before the wreck does: refused, now as before. Then the whole stream."""
    import cases
    from market import CFG
    from routes import Parked, route
    from traffic import Traffic
    def hall(*at):
        """R01 broken at APR-1, R04 on its way home with floor `at`, R05 waiting at W1, R08 in its bay."""
        r = {'R01': route('CHG-01', 'STO-D2E'), 'R04': route('CHG-04', 'STO-E2W'), 'R05': route('CHG-05', 'STO-B2W'), 'R08': Parked('CHG-08')}; f = Traffic(r, CFG['traffic']['separation_m'])
        for k, a in {'R01': (128, 146), 'R04': at, 'R05': (819, 840)}.items():
            f.tail[k], f.auth[k] = a
        f.broken.add('R01'); f.pair.add(frozenset(('R01', 'R08'))); f.wide.add('R08'); return f, route('CHG-08', ('TOW', 5.743, 3.55, 0.0))
    f, way = hall(1180, 1243); assert set(f.stuck()) == {'R04', 'R05'} and f.set('R08', way) and not f.stuck(), 'the tow is still refused'
    f, way = hall(1378, 1382); assert set(f.stuck()) == {'R04', 'R05'} and not f.set('R08', way), 'R04 cannot get out of the way of this tow, it has to be refused'
    r, ev = cases.one('random_743'); on = of(ev, 'COUPLED'); assert not r['broken_rules'] and all(q['end'] in ('DONE', 'CANCELLED') for q in r['tasks'].values()) and len(of(ev, 'DISABLED')) == 1 and len(of(ev, 'HEALTHY')) == 1 and r['closest_m'] > 1, r
    return ev, f"rule alone: at 146 s the tow is allowed, at 172 s, with R04 in its way for good, refused; random 743: R01 coupled at {on[0]['t']:.0f} s, nobody else runs down, end at {r['end_s']:.0f} s"


def a_tow_waits_for_nobody_at_work():
    """Mixed 861 to 900, fresh on 27 December, 9 of 80 runs that did not end: two faults of the first version of a_tow_opens_the_road.
    885 nearest: the tow counted on R01, which stood at its station and waited for its helper, and the helper could not get past the tow; 270 s with the wreck on its drawbar, then the tower was empty. Only robots on their way home count now.
    877 cost: the tower had floor up to the repair bay, but the check no longer saw the order that had allowed the tow, because it took the whole stretch as occupied; it stood in J-S2 for ten minutes. Before today R07 was never fetched there and five robots were given up."""
    import cases
    text = []
    for run in ('mixed_885:nearest', 'mixed_877:cost'):
        r, ev = cases.one(run); on, off = of(ev, 'COUPLED'), of(ev, 'DROPPED'); assert not r['broken_rules'] and not of(ev, 'FAULT') and len(of(ev, 'DISABLED')) == len(of(ev, 'HEALTHY')) == len(on) == len(off) == 1 and all(q['end'] == 'DONE' for q in r['tasks'].values()), r
        assert off[0]['t']-on[0]['t'] < 200, (on, off); text.append(f"{run}: in tow for {off[0]['t']-on[0]['t']:.0f} s, healthy at {of(ev, 'HEALTHY')[0]['t']:.0f} s, end at {r['end_s']:.0f} s")
    return ev, FACTS(text)


def another_way_for_the_tow():
    """Mixed 901 to 940, fresh on 27 December, 2 of 80 runs that did not end (with all older code too).
    901 cost: the only way anybody offered to fetch R01 from GATE-A turned round on W1, exactly where R04 waited for the wreck to go; refused for 780 s although there is a second way through X1 and A2S. Now the refusal names the lane and the next call asks for a way round it.
    905 nearest: robots planned the tow of R04 past the wreck R07 with less distance than the hub keeps for a tow, so they offered for ever a way that nobody can get. Now they see that there is none, and a person is asked for."""
    import cases
    r, ev = cases.one('mixed_901:cost'); no = next(e for e in of(ev, 'REFUSED') if e['task'].startswith('REC-R01') and e.get('avoid')); on = next(e for e in of(ev, 'COUPLED') if e['other'] == 'R01'); assert no['avoid'] == 'W1' and on['t']-no['t'] < 100 and len(of(ev, 'HEALTHY')) == len(of(ev, 'DISABLED')) and not of(ev, 'FAULT') and all(q['end'] == 'DONE' for q in r['tasks'].values()), r
    q, ez = cases.one('mixed_905:nearest'); down = next(e for e in of(ez, 'DISABLED') if e['robot'] == 'R04'); out = next(e for e in of(ez, 'ABANDONED') if e['robot'] == 'R04'); assert not q['broken_rules'] and out['needs'] == 'PERSON' and out['t']-down['t'] < 200, q
    return ev, f"901 cost: refused at {no['t']:.0f} s because of {no['avoid']}, coupled at {on['t']:.0f} s on another way (before: 1279 s), {len(of(ev, 'HEALTHY'))} of {len(of(ev, 'DISABLED'))} repaired; it still {'ends at' if not r['broken_rules'] else 'does not end within its limit,'} {r['end_s']:.0f} s; 905 nearest: R04 asks for a person {out['t']-down['t']:.0f} s after its breakdown (before: never), end at {q['end_s']:.0f} s"


def cancelled_in_a_handover():
    """Random 3703, fresh on 27 December: the hub cancelled T04 while its owner was asking the others who takes it over; the owner heard of it 0.2 s later and still counted an answer 0.3 s after that.
    Here the cancellation falls on every moment of such an auction (answers, choice, agreement, change of owner), over a line that loses and doubles messages. Checked from the log, apart from audit.py: after the end nobody answers, wins or owns; after the owner broke off its auction nobody is counted in it any more."""
    import cases
    from types import SimpleNamespace
    from market import Agent
    for phase in ('offers', 'chosen', 'commit'):                                 # the same for its auction for a helper. left: nothing else to do for this robot here
        out = []; a = Agent('R03', 80, out.append, None, None, names=sorted(ALL)); a.m = SimpleNamespace(task='T04', left=True); a.req = {'corr': 'R03-A1', 'kind': 'assist', 'job': {'task': 'T04+H1'}, 'phase': phase, 'offers': {'R05': {}}, 'passes': {}, 'skip': {}, 'pick': 'R05', 'try': 1}; a.hear({'type': 'cancel', 'task': 'T04'}, 1.0); did = [m.get('event', m['type']) for m in out]
        assert did == ([] if phase == 'commit' else ['CLOSED', 'cancelled']) and bool(a.req) == (phase == 'commit'), (phase, did)
    for phase in ('offers', 'chosen', 'commit'):                                 # the robot alone: what it logs and sends, and what a late answer does
        out = []; a = Agent('R03', 80, out.append, None, None, names=sorted(ALL)); a.req = {'corr': 'R03-H1', 'kind': 'handover', 'job': {'task': 'T04'}, 'phase': phase, 'offers': {'R05': {}}, 'passes': {}, 'skip': {}, 'pick': 'R05', 'try': 1}
        a.hear({'type': 'cancel', 'task': 'T09'}, 1.0); assert a.req, 'broke off the auction of another task'; out.clear(); a.hear({'type': 'cancel', 'task': 'T04'}, 1.0); did = [m.get('event', m['type']) for m in out]
        if phase == 'commit':
            assert a.req and not did, (phase, did); continue
        assert not a.req and did == ['CLOSED', 'cancelled'], (phase, did); out.clear(); late = {'from': 'R07', 'corr': 'R03-H1', 'version': 1}; a.peer_offer({**late, 'bid': {'total': 1.0}}, 1.3); a.peer_decline({**late, 'code': 'busy', 'reason': ''}, 1.3); a.peer_agreed({**late, 'from': 'R05'}, 1.3); a.on_refused({'corr': 'R03-H1', 'try': 1, 'why': ''}, 1.3); assert not out, (phase, 'late answer counted', out)
    make = lambda cancel: jobs(('QA-1', 2, {'cancel': cancel}), ('RCV-1', 4))
    bots = {f'R0{k}': 60 for k in (1, 2, 3, 4)}
    play = lambda cancel, **kw: sim.play(make(cancel), bots, seed=6, site={'work': {'T01': 400}}, **kw)
    hits, ends, coverage = 0, [], []
    for kw in ({}, {'loss': .2, 'double': .3}, {'loss': .3, 'double': .3}, {'loss': .4}):
        # Loss and duplication change the time the owner needs a handover, not just
        # the delivery of the cancellation. Anchor this profile to its own unmodified
        # trace. The cancellation trigger is the only changed input in each replay.
        baseline, wrong, _ = play(None, **kw)
        assert not wrong, (kw, wrong)
        ask = next(e for e in of(baseline, 'ANNOUNCE') if e['type'] == 'handover' and e['task'] == 'T01')
        profile_hits = 0
        for k in range(-1, 8):
            ev, wrong, _ = play(round(ask['t']+k*.1, 2), **kw)
            assert not wrong, (k, kw, wrong)
            end = next(e for e in ev if e['event'] in ('CANCELLED', 'DONE') and e['task'] == 'T01')
            ends.append(end['event'])
            assert not [e for e in ev[ev.index(end)+1:] if e.get('task') == 'T01' and e['event'] in ('ANNOUNCE', 'BID', 'PASS', 'AWARD', 'OWNER', 'ACCEPT', 'START', 'SERVED', 'DONE')], (k, kw, end)
            for shut in [e for e in of(ev, 'CLOSED') if e['type'] == 'handover']:
                opened = next(e for e in of(ev, 'ANNOUNCE') if e['auction'] == shut['auction'])
                assert opened['robot'] == shut['robot'] and opened['task'] == shut['task'] == 'T01', (k, kw, shut)
                assert not [e for e in ev[ev.index(shut)+1:] if e.get('auction') == shut['auction']], (k, kw, shut)
                assert of(ev, 'CANCEL ASKED')[0]['t'] <= shut['t'] <= end['t'], (k, kw, shut, end)
                profile_hits += 1
        coverage.append((kw, ask['t'], profile_hits))
        hits += profile_hits
    assert hits >= 10 and all(n for _, _, n in coverage) and len(ends) == 36 and set(ends) == {'CANCELLED'}, (coverage, ends)
    r, ev = cases.one('random_3703')
    assert not r['broken_rules'], r['broken_rules']
    shut = [e for e in of(ev, 'CLOSED') if e['type'] == 'handover' and e['task'] == 'T04']
    assert len(shut) == 1 and state(ev, 'T04') == 'CANCELLED', shut
    return ev, f"cancelled at 9 moments per transport profile: {hits}/36 auctions closed by their owner; no late awards or ownership changes. (profile, opening s, actual closures): {coverage}; random 3703: no broken rule"



def repair_bay_is_shared():
    """Mixed 901 cost, fresh on 27 December, not finished at its limit of 1500 s: four robots to repair, one after the other. Two of them had only waited too long in a shelter without a charger and never had an extra load, but were kept at the only charger of the repair bay for 80 s, until 80 %.
    Now such a robot leaves as soon as the forecast says that it gets home above the reserve even at worst; one that has had an extra load is still charged until it is full (R01 here, and not_fetched_for_ever)."""
    import cases
    r, ev = cases.one('mixed_901:cost'); loaded = {e['robot'] for e in of(ev, 'EXTRA LOAD', 'NO READING')}; fetched = {e['robot'] for e in of(ev, 'DISABLED') if 'battery' in e['cause']}; left = {e['robot']: e['pct'] for e in of(ev, 'CHECK')}; home = {e['robot']: e['pct'] for e in of(ev, 'HOME') if e['kind'] == 'reentry'}
    assert not r['broken_rules'] and all(q['end'] == 'DONE' for q in r['tasks'].values()) and len(of(ev, 'HEALTHY')) == len(of(ev, 'DISABLED')) == 4 and not of(ev, 'FAULT'), r; assert fetched & loaded and fetched-loaded, (fetched, loaded)
    assert all(left[k] >= 79.9 for k in fetched & loaded) and all(45 <= left[k] < 79 for k in fetched-loaded) and min(home.values()) >= 20, (left, home)
    return ev, f"901 cost: end at {r['end_s']:.0f} s, limit 1500 s; battery when leaving the repair bay {left}, with an extra load before: {sorted(fetched & loaded)}, without: {sorted(fetched-loaded)}; at home {home}"


def nobody_can_come():
    """Negative controls. No robot with a drawbar in the hall; a robot jammed at 45 degrees against a rack; a stalled robot in an aisle, where the way in would lead past whatever stopped it: refused with a reason, a person is asked for, and the tasks are settled."""
    from routes import refusal
    ev, wrong, s = sim.play(jobs(('RCV-1', 2), ('QA-1', 60)), {k: 80 for k in ('R01', 'R04', 'R06')}, seed=1, site={'fault': [{'id': 'FAULT-1', 'served_s': 3, 'task': 'T01'}]}, limit=2000); a = of(ev, 'ABANDONED'); assert not wrong, wrong; assert len(a) == 1 and a[0]['needs'] == 'PERSON' and not of(ev, 'COUPLED') and state(ev, 'T02') == 'DONE' and state(ev, 'T01') == 'UNREACHABLE', (a, s)
    rack = refusal('CHG-05', ('TOW', 11.45, 9.95, 2.356)); aisle = ('TOW', 12.2, 10.7, 1.571); free, stalled = refusal('CHG-05', aisle), refusal('CHG-05', (*aisle, 'stalled')); solid = refusal('CHG-05', ('TOW', 4.05, 11.2+30, 0.0)); assert rack and stalled and not free, (rack, stalled, free)
    return ev, f"no drawbar in the hall: {a[0]['robot']} asks for a person after {a[0]['t']-of(ev, 'DISABLED')[0]['t']:.0f} s, T01 reported as not reachable, T02 done; at a rack: '{rack.split(' (')[0]}'; stalled in an aisle: '{stalled.split(' (')[0]}', the same place after a motor fault can be reached"


def fetched_if_reachable():
    """The owner's rule of 27 December: whoever can be reached is fetched, repaired and works again (gates_blocked); whoever really cannot be reached stays where it is and asks for a person (out_of_reach: no gate left that a robot fits through)."""
    import scenarios
    from score import outcome
    text = []
    for name in ('gates_blocked', 'out_of_reach'):
        c = scenarios.load(name)
        for seed in (1, 2, 3):
            ev, wrong, s = sim.play(c['tasks'], c['battery'], 'cost', c['closed'], seed=seed, site=c['site'], clear=c['clear'], limit=c['limit_s']); miss = outcome(ev, c['expect']); assert not wrong and not miss, (name, seed, wrong, miss)
            if name == 'out_of_reach':
                a = of(ev, 'ABANDONED'); assert len(a) == 1 and a[0]['needs'] == 'PERSON' and not of(ev, 'COUPLED') and state(ev, 'T01') == state(ev, 'T02') == 'UNREACHABLE', (seed, a)
        text.append(f"{name}: 3 seeds as expected, last end at {s['end_s']:.0f} s")
    return ev, '; '.join(text)


def last_seconds():
    """drain_kinds, seed 1, with point robots: R03 had 1.2 s of 9 s left at the station, looked for a substitute for them, and another robot had to drive there again; the job was done 260 s later. Now it finishes what takes less time than finding somebody."""
    import scenarios
    from score import outcome
    c = scenarios.load('drain_kinds'); get = lambda w: {k: v[w] for k, v in c['trouble'].items() if w in v}; text = []
    for seed in range(1, 7):
        ev, wrong, s = sim.play(c['tasks'], c['battery'], 'cost', c['closed'], seed=seed, drain=get('drain'), no_meter=get('no_meter'), site=c['site'], limit=c['limit_s']); miss = outcome(ev, c['expect']); assert not wrong and not miss, (seed, wrong, miss); text.append(f"{s['lowest_pct']:.0f}")
    return ev, f"6 seeds: everything as expected, no rule broken; lowest battery {', '.join(text)} %"


CASES = (both_gates_for_good, one_wreck_one_tile, yard_open_again, no_partner, partner_empty, cancelled_while_asking, to_the_repair_bay, no_stop_in_a_crossing, ready_robot_gets_out, held_back_robots_stay, noisy_meter, names_the_wreck, tow_keeps_its_distance, bay_kept_for_the_tow, nothing_waits_for_ever, fetched_from_the_shelter, three_breakdowns, broken_twice, tower_breaks_down, not_fetched_for_ever, repair_bay_is_left, the_way_home_is_no_job, a_tow_opens_the_road, a_tow_waits_for_nobody_at_work, another_way_for_the_tow, cancelled_in_a_handover, repair_bay_is_shared, nobody_can_come, fetched_if_reachable, last_seconds)


def run(i):
    f = CASES[i]
    try:
        ev, text = f(); return f.__name__, 'PASS', text, ev
    except Exception as e:
        import traceback
        return f.__name__, 'FAIL', f'{type(e).__name__}: {e} '+traceback.format_exc()[-300:].replace('\n', ' | '), []


if __name__ == '__main__':
    from multiprocessing import Pool
    out = sys.argv[1] if len(sys.argv) > 1 else ROOT+'/results/offline/planted'; os.makedirs(out, exist_ok=True)
    with Pool(int(os.environ.get('PROCS', 6))) as p:
        res = p.map(run, range(len(CASES)), chunksize=1)
    for name, ok, text, ev in res:
        print(f'{ok}: {name}: {text}'); json.dump(ev, open(f'{out}/{name}.json', 'w')) if ev else None
    json.dump({'result': 'PASS' if all(r[1] == 'PASS' for r in res) else 'FAIL', 'cases': {r[0]: [r[1], r[2]] for r in res}}, open(out+'/result.json', 'w'), indent=1); sys.exit(any(r[1] != 'PASS' for r in res))
