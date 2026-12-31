#!/usr/bin/env python3
"""Phase 8, everything that can be checked without a simulator: the books of the loads, every step and fault of a handling, the log's ledger, the scorer on made-up measurements, the load routes, and the load scenarios with point robots.
Point robots have no weight, friction or tilting: a pass here says nothing about the fork itself.
usage: test_payload.py [--rules] [--play SEEDS] [--same BASELINE]      no option = --rules --play 3
  --same: BASELINE is the unchanged Phase 7 folder; runs without loads have to come out exactly as there"""
import csv
import json
import math
import os
import subprocess
import sys
import tempfile

import numpy as np

import payload as P
import scenarios
import sim
from market import Agent, Hub, task
from routes import G, ROOT, route
from score import outcome

of = lambda ev, *n: [e for e in ev if e['event'] in n]; DT = .1


# ---------------------------------------------------------------- the rules, one by one. N1 to N8: the negative controls of ACCEPTANCE_PHASE8.md

def books():
    b = P.Book({'A': 'RCV-1D', 'B': 'STO-A1E'}); assert b.take('A', 'R01', 'DSP-1D', 0) and b.at['A'] == 'RCV-1D'      # N1: taken from where the books do not have it
    assert not b.take('A', 'R01', 'RCV-1D', 0) and b.at['A'] == 'R01'; assert b.take('A', 'R01', 'RCV-1D', 0) and b.put('A', 'R01', 'DSP-1D', 0) and b.at['A'] == 'R01'      # N2: the same message again, and one with an old number
    assert b.put('A', 'R02', 'DSP-1D', 1) and b.put('A', 'R01', 'STO-A1E', 1) and b.at['A'] == 'R01'      # by somebody who does not have it; onto rails that are taken
    assert not b.put('A', 'R01', 'DSP-1D', 1) and b.at == {'A': 'DSP-1D', 'B': 'STO-A1E'}; b.lose('A'); assert b.take('A', 'R01', 'DSP-1D', 2) and b.at['A'] is None


def hub(*jobs):
    log = []; h = Hub(['R01', 'R02'], [task(f'T{i+1:02}', a, 0, load='KLT-1', to=b) for i, (a, b) in enumerate(jobs)], 'cost', lambda m: None, lambda event, robot='', **kw: log.append({'event': event, 'robot': robot, **kw}), loads={'KLT-1': 'RCV-1D'}); h.start(0.0); return h, h.tasks['T01'], log


def hubs():
    # Regression: ordinary queued tasks have no `to`; payload destination reservations are still required.
    from market import pad_of, OFF_LANE
    a, b = task('NORMAL', 'QA-1', 0), task('CARGO', 'RCV-1D', 0, load='KLT-1', to='DSP-1D')
    h = Hub(['R01'], [a, b], 'cost', lambda m: None, lambda *args, **kw: None, loads={'KLT-1': 'RCV-1D'}); h.start(0.0)
    h.tasks['NORMAL']['state'] = 'QUEUED'; assert 'to' not in h.tasks['NORMAL']; normal, target = pad_of('QA-1'), pad_of('DSP-1D'); assert normal in OFF_LANE and target in OFF_LANE
    assert normal not in h.pads() and target in h.pads(); h.tasks['CARGO']['state'] = 'QUEUED'; assert target not in h.pads() and pad_of('RCV-1D') not in h.pads()
    print('pad reservation regression: ordinary missing-to task accepted; payload destination protected', flush=True)
    h, a, _ = hub(('RCV-1D', 'STO-A1E'), ('RCV-1D', 'DSP-1D')); b = h.tasks['T02']; a['state'] = b['state'] = 'QUEUED'; assert not h.waits_for_load(a, 1.0); a['robot'], a['state'] = 'R01', 'ASSIGNED'; assert h.waits_for_load(b, 1.0) and b['state'] == 'QUEUED'      # N3: a second task for a load that somebody is working on has to wait
    for rails, word, code in ((True, 'DONE', None), (False, 'FAILED', 'NOT CONFIRMED')):      # N4: the robot says "set down"; what counts is what the rails of the place say
        h, a, log = hub(('RCV-1D', 'STO-A1E')); a.update(robot='R01', state='ASSIGNED', version=1); h.bots['R01']['task'] = 'T01'; m = {'load': 'KLT-1', 'task': 'T01', 'seconds': 20.0}
        h.moved('LOADED', 'R01', h.bots['R01'], {**m, 'at': 'RCV-1D', 'token': 0}, a, True, 10.0); assert a['phase'] == 'bring' and a['station'] == 'STO-A1E' and h.book.at['KLT-1'] == 'R01'
        h.moved('PLACED', 'R01', h.bots['R01'], {**m, 'at': 'STO-A1E', 'token': 1}, a, True, 50.0); h.confirm(50.1); assert a['state'] == 'ASSIGNED', 'done before the rails had said anything'
        h.see('STO-A1E', rails, rails, 50.2); h.confirm(50.3); h.see('STO-A1E', rails, rails, 53.3); h.confirm(53.4); assert a['state'] == word and (code is None or any(e.get('code') == code for e in of(log, 'FAILED'))), (rails, a['state'], log)
    h, a, log = hub(('RCV-1D', 'STO-A1E')); a.update(robot='R01', state='ASSIGNED', version=1); h.moved('LOADED', 'R01', h.bots['R01'], {'load': 'KLT-1', 'task': 'T01', 'seconds': 20.0, 'at': 'STO-A1E', 'token': 0}, a, True, 10.0); assert of(log, 'LOAD REFUSED') and a['state'] == 'FAILED' and h.book.at['KLT-1'] == 'RCV-1D'      # N1 again, through the hub


def rail_topics():
    expected = {'RCV-1D': '/rails/RCV_1D', 'STO-A1E': '/rails/STO_A1E', 'DSP-1D': '/rails/DSP_1D'}
    assert {q: P.rail_topic(q) for q in P.PLACES} == expected and len(set(expected.values())) == len(P.PLACES)
    print('rail topics: stable logical IDs, unique ROS-safe transport tokens', flush=True)


def scenario_offsets():
    # YAML 1.1 treats bare "off" as a boolean key; these actual scenario fixtures must retain their declared offsets.
    from routes import DOCKS
    c = scenarios.load('load_misaligned'); v = c['loads']['KLT-1']; assert v['off'] == [0, .145, 0] and False not in v
    r = P.PointRig('R01', c['loads']); rails = r.rails('RCV-1D', 1.0); assert rails['left'] and not rails['right'], rails
    assert scenarios.load('docking_shifted')['dock']['RCV-1D'] == [round(a+b,4) for a,b in zip(DOCKS['RCV-1D']['tote'], (.03,.04,4))]
    print('fixture offsets: actual one-rail load and shifted tote verified; no threshold changed', flush=True)


def robots():
    nothing = lambda *a: None; a, b = Agent('R01', 90, nothing, nothing, nothing, fork=nothing), Agent('R02', 90, nothing, nothing, nothing); job = {'kind': 'task', 'station': 'STO-A1E', 'load': 'KLT-1', 'to': 'DSP-1D', 'phase': 'take'}
    assert b.unfit(job)[0] == 'skill' and a.unfit(job) is None                    # N6: without a fork no bid
    assert a.unfit({**job, 'phase': 'bring'})[0] == 'skill'; a.cargo = {'load': 'KLT-1', 'token': 1}; assert a.unfit({**job, 'phase': 'bring'}) is None and a.unfit(job)[0] == a.unfit({'kind': 'task', 'station': 'QA-1'})[0] == 'loaded'      # N7: only who has it on the deck brings it, and does nothing else before
    read = lambda slide: {'slide': slide, 'lift': 0.0, 'load_N': 0.0, 'left': False, 'right': False, 'support_stowed': True}; a.t = 5.0; assert not a.stowed; a.feel(read(.2), 5.0); assert not a.stowed; a.feel({**read(0.0),'support_stowed':False},5.0); assert not a.stowed; a.feel({k:v for k,v in read(0.0).items() if k!='support_stowed'},5.0); assert not a.stowed; a.feel(read(0.0), 5.0); assert a.stowed; a.t = 5.0+P.CHECK['silent_s']+.1; assert not a.stowed and b.stowed      # N5: no driving with the fork out, nor if it does not answer


def work(what, rig, place, off=(0.0, 0.0, 0.0), t=0.0):
    """One handling against the point rig: its result and the time after it."""
    h = P.Handling(what, lambda s, l=0.0: rig.order(s, l, t), off, t)
    while t < 400:
        t = round(t+DT, 3); rig.step(t, DT, place); r = h.step(t, rig.fork(t), rig.rails(place, t))
        if r:
            return r, t
    raise AssertionError(f'{what} never ends')


def handlings():
    rig = lambda f=None, **v: P.PointRig('R01', {'K': {'at': 'RCV-1D', **v}}, f); g = rig(); r, t = work('take', g, 'RCV-1D'); assert r['ok'] and r['aboard'] and r['stowed'] and g.at['K'] == 'R01' and abs(r['kg']-P.PAY['load']['kg']) < .1; first = r['seconds']
    r, t = work('set', g, 'DSP-1D', t=t); assert r['ok'] and not r['aboard'] and r['stowed'] and g.at['K'] == 'DSP-1D'; print(f"handling: taken in {first} s, set down in {r['seconds']} s with the drives' nominal speeds (forecast: {P.PAY['plan_s']} s)")
    for code, f, v, off in (('MISSING', None, {'missing': True}, (0, 0, 0)), ('MISPLACED', None, {'off': [0, .145, 0]}, (0, 0, 0)), ('TOO HEAVY', None, {'kg': 9}, (0, 0, 0)), ('NOT ALIGNED', None, {}, (.06, 0, 0)), ('NOT ALIGNED', None, {}, (0, 0, 4)), ('FORK', {'jam_out': .4}, {}, (0, 0, 0))):
        g = rig(f, **v); r, t = work('take', g, 'RCV-1D', off); assert not r['ok'] and r['code'] == code and r['stowed'] and not r['aboard'] and g.at['K'] == (None if v.get('missing') else 'RCV-1D'), (code, r, g.at)      # the load stays where it was, the fork is in
        if code == 'FORK':
            assert work('take', g, 'RCV-1D', t=t)[0]['ok']                        # the fault counts once: the second try works
    g = P.PointRig('R01', {'K': {'at': 'RCV-1D'}}, {'jam_down': True}); _, t = work('take', g, 'RCV-1D'); r, t = work('set', g, 'DSP-1D', t=t); assert not r['ok'] and r['aboard'] and r['stowed'] and g.at['K'] == 'R01', (r, g.at); assert work('set', g, 'DSP-1D', t=t)[0]['ok'] and g.at['K'] == 'DSP-1D'
    g = P.PointRig('R01', {'K': {'at': 'RCV-1D'}, 'X': {'at': 'DSP-1D', 'unknown': True}}); _, t = work('take', g, 'RCV-1D'); r, _ = work('set', g, 'DSP-1D', t=t); assert not r['ok'] and r['code'] == 'OCCUPIED' and r['aboard'] and g.at == {'K': 'R01', 'X': 'DSP-1D'}
    h, r, t = P.Handling('take', lambda *a: None, (0, 0, 0), 0.0), None, 0.0      # fork and rails never answer
    while r is None and t < 60:
        t += DT; r = h.step(t, None, None)
    assert r and r['code'] == 'NO READING' and not r['stowed']


def ledgers():
    """N8 and its relatives: the audit works from the raw log alone."""
    def log(fault=None):
        ev = [{'event': 'LOADS', 'robot': '', 'at': {'K': 'RCV-1D'}}, {'event': 'TASK', 'robot': '', 'task': 'T1', 'load': 'K', 'to': 'STO-A1E'}, {'event': 'OWNER', 'robot': 'R01', 'task': 'T1', 'version': 1}, {'event': 'HANDLING', 'robot': 'R01', 'task': 'T1', 'load': 'K', 'at': 'RCV-1D'}, {'event': 'LOADED', 'robot': 'R01', 'task': 'T1', 'version': 1, 'load': 'K', 'at': 'RCV-1D', 'token': 0},
              {'event': 'HANDLING', 'robot': 'R01', 'task': 'T1', 'load': 'K', 'at': 'STO-A1E'}, {'event': 'PLACED', 'robot': 'R01', 'task': 'T1', 'version': 1, 'load': 'K', 'at': 'STO-A1E', 'token': 1}, {'event': 'DONE', 'robot': 'R01', 'task': 'T1', 'load': 'K', 'rails': True}]; ev = [{'t': float(i), **e} for i, e in enumerate(ev)]
        if fault == 'never taken':
            del ev[4]
        if fault == 'old token':
            ev[6]['token'] = 0
        if fault == 'wrong place':
            ev[6]['at'] = 'DSP-1D'
        if fault == 'not its task':
            ev[4]['robot'] = ev[3]['robot'] = 'R02'
        if fault == 'rails silent':
            del ev[7]['rails']
        if fault == 'never set down':
            del ev[6]
        if fault == 'drives meanwhile':
            ev.insert(4, {'t': 3.5, 'event': 'GO', 'robot': 'R01', 'task': 'T1'})
        return P.ledger(ev)[0]
    faults = 'never taken', 'old token', 'wrong place', 'not its task', 'rails silent', 'never set down', 'drives meanwhile'; assert not log(), log()
    for f in faults:
        assert log(f), f
    print(f'ledger: a clean log passes, {len(faults)} planted breaches are found')


def scorer():
    """judge() on made-up true poses: a perfect run passes, every planted fault is caught."""
    place = 'STO-A1E'; rest = P.PAY['deck']['top']+P.PAY['load']['size'][2]/2

    def log(fault=None):
        run = tempfile.mkdtemp(); a, b = (P.rails_at(p, G) for p in ('RCV-1D', place)); w0, w1 = (G[p]['work'] for p in ('RCV-1D', place)); rows, t = [], np.arange(0, 60, .05); pose = lambda s: (*w0[:2], math.radians(w0[2])) if s < 20 else (*w1[:2], math.radians(w1[2])) if s > 40 else tuple(p+(q-p)*(s-20)/20 for p, q in zip((*w0[:2], math.radians(w0[2])), (*w1[:2], math.radians(w1[2]))))
        T = {'R01': np.array([[s, *pose(s)] for s in t])}
        if fault == 'base moves':
            T['R01'][(t > 6) & (t < 9), 1] += .03
        ev = [{'t': x, 'event': e, 'robot': k, **m} for x, e, k, m in ((0.0, 'LOADS', '', {'at': {'K': 'RCV-1D'}}), (0.0, 'READY', '', {}), (5.0, 'HANDLING', 'R01', {'load': 'K', 'at': 'RCV-1D'}), (12.0, 'LOADED', 'R01', {'load': 'K', 'at': 'RCV-1D', 'token': 0, 'task': 'T'}), (45.0, 'HANDLING', 'R01', {'load': 'K', 'at': place}), (52.0, 'PLACED', 'R01', {'load': 'K', 'at': place, 'token': 1, 'task': 'T'}), (59.9, 'END', '', {}))]
        if fault == 'nobody took it':
            ev = [e for e in ev if e['event'] not in ('HANDLING', 'LOADED', 'PLACED')]
        for s in t:
            x, y, w = a if s < 12 else pose(s) if s < 52 else b; z, tilt = rest, 0.0
            if fault == 'slips' and 30 < s < 52:
                x += .05
            if fault == 'badly set down' and s >= 52:
                x += .06
            if fault == 'fell' and s >= 52:
                z = .11
            if fault == 'tilts' and 30 < s < 31:
                tilt = 8.0
            if not (fault == 'hole in the log' and 20 < s < 22):
                rows.append((s, 'pose', 'K', x, y, z, w, tilt, ''))
        rows += [(33.0, 'touch', 'K', '', '', '', '', '', 'RACK-A1::link::post')] if fault == 'touches a rack' else []
        if fault != 'no log':
            with open(run+'/payload.csv', 'w', newline='') as f:
                c = csv.writer(f); c.writerow(('t', 'what', 'load', 'x', 'y', 'z', 'yaw', 'tilt_deg', 'with')); c.writerows(rows)
        return P.judge(run, ev, T, G, {'K': {'at': 'RCV-1D'}})[1]
    assert not log(), log(); faults = {'base moves': 'moved while', 'slips': 'slipped', 'tilts': 'slipped', 'badly set down': 'where it belongs', 'fell': 'where it belongs', 'touches a rack': 'touched', 'hole in the log': 'not complete', 'no log': 'missing', 'nobody took it': 'nobody took'}
    for f, word in faults.items():
        assert any(word in w for w in log(f)), (f, log(f))
    print(f'scorer: a perfect made-up run passes, {len(faults)} planted faults are caught')


def shifted_untouched_scorer():
    """The intended one-rail refusal is judged against the declared actual spawn, not a fictional nominal placement.
    No shift exemption for a load that was handled, a wrong ledger station, or physical movement/touch."""
    x, y, w = P.rails_at('RCV-1D', G); off = (0, .145, 0)
    sx, sy = x-off[1]*math.sin(w), y+off[1]*math.cos(w)
    z = P.PAY['deck']['top']+P.PAY['load']['size'][2]/2
    from copy import deepcopy
    ev = [{'t':0,'event':'LOADS','robot':'','at':{'K':'RCV-1D'}},
          {'t':0,'event':'READY','robot':''},{'t':2,'event':'END','robot':''}]
    with tempfile.TemporaryDirectory() as run:
        def check(fault=None):
            events = deepcopy(ev); loads = {'K':{'at':'RCV-1D','off':list(off)}}
            if fault == 'false book':
                events[0]['at']['K'] = 'STO-A1E'
            if fault == 'undeclared':
                del loads['K']['off']
            if fault == 'handled':
                events[2:2] = [{'t': .3,'event':'HANDLING','robot':'R01','load':'K','at':'RCV-1D'},
                               {'t': .5,'event':'LOADED','robot':'R01','load':'K','at':'RCV-1D','token':0},
                               {'t': 1.0,'event':'HANDLING','robot':'R01','load':'K','at':'RCV-1D'},
                               {'t': 1.5,'event':'PLACED','robot':'R01','load':'K','at':'RCV-1D','token':1}]
            tt = np.arange(0,2.1,.05); rows=[]
            for q in tt:
                X,Y,Z,W,A = sx,sy,z,w,0
                if fault == 'nominal instead': X,Y=x,y
                if fault == 'returned after disturbance' and .6<q<1.6: X+=.06
                if fault == 'static incorrect shift': Y+=.06
                if fault == 'drop': Z-=.04
                if fault == 'tilt': A=4
                if fault == 'yaw': W+=math.radians(6)
                if fault == 'log hole' and .5<q<1.5: continue
                rows.append((q,'pose','K',X,Y,Z,W,A,''))
            if fault == 'touch': rows.append((.7,'touch','K','','','','','','R01::fork'))
            with open(run+'/payload.csv','w',newline='') as f:
                c=csv.writer(f);c.writerow(('t','what','load','x','y','z','yaw','tilt_deg','with'));c.writerows(rows)
            truth={'R01':np.array([[q, x,y,w] for q in tt])}
            return P.judge(run,events,truth,G,loads)
        good, why = check()
        assert not why and [m for m in good['moves'] if m['what']=='declared_shift_untouched' and m['ok']], (good,why)
        for f in ('false book','undeclared','handled','nominal instead','returned after disturbance','static incorrect shift','drop','tilt','yaw','log hole','touch'):
            result,why = check(f)
            assert why,(f,result)
            if f in ('false book','undeclared','handled'):
                assert not any(m['what']=='declared_shift_untouched' for m in result['moves']), (f,result)
        print('shifted refusal scorer: declared untouched pose passes; 11 planted wrong location, handling, disturbance, height/tilt/yaw, missing evidence and contact controls refused')


def early_overload():
    """Existing rating is applied during ascent, without pretending stale force is valid or opening a second upward command."""
    limit=P.CHECK['rated_kg']*9.81
    def trial(force, age=0, rail_age=0, name='up', what='take'):
        calls=[];h=P.Handling(what,lambda *a:calls.append(a),(0,0,0),0)
        h.n=next(i for i,s in enumerate(h.steps) if s[0]==name);h.since=0
        fork={'t':1-age,'slide':P.REACH,'lift':.024,'load_N':force,'left':False,'right':False,'support_stowed':False}
        rails={'t':1-rail_age,'left':True,'right':True}
        assert h.step(1,fork,rails) is None
        return h,calls,fork,rails
    for force in (0,-2,49.05,51.13,limit-.001,limit):
        h,c,_,_=trial(force);assert not h.failed and c==[(P.REACH,P.HIGH)],(force,c,h.failed)
    for name in ('up','weigh'):
        h,c,f,r=trial(limit+.15,name=name)
        assert h.failed[0]=='TOO HEAVY' and c==[(P.REACH,P.LOW)] and h.name=='back'
        # Once the existing filtered reading exceeds the rating, even a subsequent
        # noise/downward reading cannot restart the lift in this attempt.
        f.update(t=1.1,load_N=48.0);r['t']=1.1;h.step(1.1,f,r)
        assert h.failed[0]=='TOO HEAVY' and all(v[1]==P.LOW for v in c)
    for age,ra in ((P.CHECK['silent_s']+.01,0),(0,P.CHECK['silent_s']+.01)):
        h,c,_,_=trial(limit+10,age,ra);assert not h.failed and not c
    h,c,_,_=trial(49.05,what='set');assert not h.failed and c==[(0.0,P.HIGH)]
    # Noise in realistic accepted native envelopes never crosses the unchanged rating;
    # every fresh true over-limit filtered sample is conservatively refused.
    print('early overload: 6 normal/boundary controls, fresh threshold crossing in UP/WEIGH, latched rollback under lower reading, two stale force/rail cases inhibit rise, SET unaffected')


def ways():
    """Every load route exists, begins exactly like the ordinary one, stops at both places and ends in the bay; what is no load route is refused."""
    for a, b in (('RCV-1D', 'STO-A1E'), ('STO-A1E', 'DSP-1D'), ('RCV-1D', 'DSP-1D')):
        r = route('CHG-01', a); q = route(r.key, r.station, 'LOAD:'+b, ()); assert q and [w for _, w in q.stops] == ['serve', 'place'] and np.array_equal(q.xy[:r.station+1], r.xy[:r.station+1]), (a, b)
        assert math.dist(q.xy[q.stops[1][0]], G[b]['work'][:2]) < .01 and math.dist(q.xy[-1], G['CHG-01']['work'][:2]) < .01 and q.station_id == b
        assert route(r.key, r.station, 'LOAD:'+a, ()) is None and route(r.key, r.station-50, 'LOAD:'+b, ()) is None      # to the same place; from the middle of the road
        for h in [h for h in q.holds if r.station < h < q.stops[1][0]]:
            x = route(q.key, h, 'home', ()); assert x is None or not x.stops, (a, b, h)


# ---------------------------------------------------------------- the load scenarios with point robots, real decisions, messages and traffic rules

def play(name, seed):
    c = scenarios.load(name); t = lambda w: {k: v[w] for k, v in c['trouble'].items() if w in v}
    return (c, *sim.play(c['tasks'], c['battery'], seed=seed, limit=c['limit_s'], site=c['site'], clear=c['clear'], drain=t('drain'), dead=t('dies_at_s'), dock=c.get('dock'), blind=t('dock_blind'), loads=c['loads'], fork_faults=c['fork_faults'], rise=scenarios.rise(c)))


def details(name, ev):
    """What the expectations in scenarios.yaml cannot say. Returns what is wrong."""
    last = {}; t = lambda n, **kw: next((e['t'] for e in of(ev, n) if all(e.get(k) == v for k, v in kw.items())), None); at = P.ledger(ev)[1]['at_end'].get('KLT-1')
    for e in of(ev, 'DONE', 'FAILED', 'CANCELLED', 'UNREACHABLE'):
        last[e['task']] = e
    code = last['T01'].get('code'); others = [e for e in of(ev, 'BID', 'AWARD') if e['robot'] != 'R01' and e['task'] in {q['task'] for q in of(ev, 'TASK') if q.get('load')}]
    end = {'load_dispatch': 'DSP-1D', 'load_chain': 'DSP-1D', 'load_fleet': 'DSP-1D', 'load_missing': 'RCV-1D', 'load_misaligned': 'RCV-1D', 'load_heavy': 'RCV-1D', 'load_cancel': 'RCV-1D', 'load_lost': None, 'load_agent_dies': 'R01', 'load_occupied': 'R01'}.get(name, 'STO-A1E')
    return [w for bad, w in ((bool(others), f'another robot bid for a load: {others[:1]}'), (at != end, f'the load ends at {at}, not at {end}'),
        (name in ('load_missing', 'load_misaligned', 'load_heavy', 'load_occupied') and code != 'HANDLING', f'closed with code {code}'), (name == 'load_lost' and code != 'LOAD LOST' or name == 'load_agent_dies' and code != 'LOAD ABOARD', f'failed with code {code}'),
        (name == 'load_chain' and not (t('DONE', task='T01') or 1e9) < (t('AWARD', task='T02') or 0), 'the second task was given away before the first was done'),
        (name == 'load_cancel' and t('DONE', task='RET-T01') is None, 'the load was not brought back'), (name in ('load_blocked', 'load_low', 'load_breakdown') and len(of(ev, 'LOADED')) != 1, 'the load was taken more than once'),
        (name == 'load_breakdown' and not (t('LOADED') or 1e9) < (t('DISABLED') or 0) < (t('HEALTHY') or 0) < (t('PLACED') or 0), 'not in the order: taken, broken down, repaired, delivered')) if bad]


def scenes(seeds):
    res, bad = {}, []; os.makedirs(ROOT+'/results/offline', exist_ok=True)
    for name in [n for n in scenarios.FILE if n.startswith('load_')]:
        for seed in range(seeds):
            c, ev, wrong, s = play(name, seed); miss = outcome(ev, c['expect'])+details(name, ev)+wrong[:4]; res[f'{name} {seed}'] = {'ok': not miss, 'why': miss, 'end_s': s['end_s'], 'lowest_pct': s['lowest_pct']}; bad += [name] if miss else []; print(f"{'ok  ' if not miss else 'FAIL'} {name} seed {seed}: end at {s['end_s']:.0f} s, lowest battery {s['lowest_pct']} %", *miss, sep='\n       ' if miss else ' ', flush=True)
            json.dump(res, open(ROOT+'/results/offline/payload.json', 'w'), indent=1)
    assert not bad, f'{len(bad)} of {len(res)} runs not as expected'; print(f'{len(res)} runs of {len(res)//seeds} load scenarios as expected')


def same(baseline):
    """Runs without a load: the same events, one by one, as with the code of Phase 7."""
    code = "import sys, json, hashlib; sys.path.insert(0, sys.argv[1]+'/scripts'); sys.dont_write_bytecode = True; import scenarios, sim\nfor n in ('docking_two', 'helper', 'tile', 'breakdown', 'mixed_3'):\n    c = scenarios.load(n); t = lambda w: {k: v[w] for k, v in c['trouble'].items() if w in v}; ev = sim.play(c['tasks'], c['battery'], seed=1, site=c['site'], clear=c['clear'], drain=t('drain'), dock=c.get('dock'), limit=c['limit_s'])[0]; print(n, len(ev), hashlib.sha256(json.dumps(ev).encode()).hexdigest())"
    a, b = (subprocess.run([sys.executable, '-c', code, r], capture_output=True, text=True, check=True).stdout for r in (baseline, ROOT)); assert a == b, a+b; print('runs without loads: event by event as in Phase 7\n'+a)


if __name__ == '__main__':
    arg = sys.argv[1:]; opt = lambda n, d: arg[arg.index(n)+1] if n in arg else d
    if not arg or '--rules' in arg:
        for f in (books, hubs, rail_topics, scenario_offsets, robots, handlings, ledgers, scorer, shifted_untouched_scorer, early_overload, ways):
            f(); print('ok  ', f.__name__, flush=True)
    if not arg or '--play' in arg:
        scenes(int(opt('--play', 3)))
    if '--same' in arg:
        same(opt('--same', None))
    print('Phase 8 offline checks passed. The fork, friction and tipping are not covered here')
