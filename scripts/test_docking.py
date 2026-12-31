#!/usr/bin/env python3
"""Checks for docking stations that need no simulator: the small pure functions, and the decisions of fleet and robot around a docking, with point robots. usage: test_docking.py
Nothing here shows that a camera finds a tote (test_camera.py does that for made-up pictures) or that a robot docks (only Gazebo runs do)."""
import math
import sys

import numpy as np

import scenarios
import sim
from docking import astray, lone
from make_run import DOCK, optical
from routes import DOCKS, pad_of, route
from score import outcome

NAMES = ('docking_one', 'docking_shifted', 'docking_lost', 'docking_second_try', 'docking_missing', 'docking_cancel', 'docking_agent_dies', 'docking_two', 'docking_low', 'docking_fleet'); of = lambda ev, *n: [e for e in ev if e['event'] in n]


def play(name, seed, **change):
    c = {**scenarios.load(name), **change}; t = lambda w: {k: v[w] for k, v in c['trouble'].items() if w in v}
    ev, wrong, s = sim.play(c['tasks'], c['battery'], 'cost', c['closed'], seed=seed, site=c['site'], clear=c['clear'], limit=c['limit_s'], dock=c['dock'], blind=t('dock_blind'), dead=t('dies_at_s')); return c, ev, wrong, s


def pure():
    r = [2.0]*9; assert (lone(r) == np.float32(r)).all()
    r[4] = .222; assert np.isinf(lone(r)[4]) and np.isfinite(lone(r)).sum() == 8, 'one beam on its own wheel'
    r[5] = .230; assert np.isfinite(lone(r)).all(), 'two beams side by side are something real'
    r = [.222]+[math.inf]*7+[.222]; assert np.isinf(lone(r)).all(), 'first and last beam, nothing around them'
    a, b = (5.0, 11.2), (4.05, 11.2); assert astray((4.5, 11.3), a, b) == 0 == astray((5.1, 11.2), a, b) and abs(astray((4.5, 10.9), a, b)-.10) < 1e-9 and abs(astray((3.7, 11.2), a, b)-.20) < 1e-9 and abs(astray((5.3, 11.2), a, b)-.15) < 1e-9
    p = DOCK['camera']['pitch']; x, y, z, w = optical(p); ahead = 2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y); right = 1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y); assert np.allclose(ahead, (math.cos(p), 0, -math.sin(p))) and np.allclose(right, (0, -1, 0)), 'the picture is upside down or looks the wrong way'
    for s in DOCKS:
        r = route('CHG-01', s); i, j, back = r.sec[r.dock]; assert j == r.station and not back and route('CHG-01', pad_of(s)).dock == -1


def ownership_guards():
    from market import Agent, Mission
    # Positive control: a valid result for the currently owned job.
    # Negative controls: the same physically successful callback arrives after
    # cancellation, release, or a stop at a hazard. None may authorize work.
    for field in (None, 'cancelled', 'finished', 'done', 'cap'):
        messages, commands = [], []
        a = Agent('R01',90,messages.append,lambda *x:commands.append(x),lambda:None)
        r = route('CHG-01', 'RCV-1D')
        m = a.m = Mission(1, 'task', {'task':'T01','version':1,'station':'RCV-1D','left_s':8},r,0)
        m.sec = r.dock; m.i, m.auth = r.sec[r.dock][:2]; m.end = m.auth; m.busy = True
        a.state = 'BUSY'
        if field:
            setattr(m,field,1)
        a.on_dock({'ok':True,'why':'docked','seconds':15,'recoveries':0}, 60)
        ev = [o['event'] for o in messages if o['type']=='event']
        if field is None:
            assert m.result is True and ev==['DOCKED']
        else:
            assert m.result is None and not m.busy and ev==['DOCK STOPPED'], (field,ev)
            # At the pad the robot has no return-floor grant yet; wait, not
            # another DockTote goal. (The next stage will back out.)
            a.move(m,60.1)
            assert not commands, (field,commands)
    print('ownership guards: one current result accepted, four stale success cases stopped; no restart without return grant')


def scenes(seeds):
    """Every docking scenario of config/scenarios.yaml comes out as expected, and only a robot with a camera is ever sent."""
    for name in NAMES:
        for seed in seeds:
            c, ev, wrong, s = play(name, seed); miss = outcome(ev, c['expect']); assert not wrong and not miss, (name, seed, wrong[:3], miss)
            sent = {e['robot'] for e in of(ev, 'AWARD') if e['station'] in DOCKS}; assert sent <= set(DOCK['robots']), (name, sent)
            last = [e for e in of(ev, 'UNREACHABLE') if e['task'] == 'T01']; assert name != 'docking_missing' or last and last[-1]['code'] == 'DOCKING' and not of(ev, 'DISABLED', 'FAULT'), (name, seed, last)
            if name in ('docking_missing', 'docking_cancel'):
                from audit import audit
                on_task = lambda kind: [e for e in of(ev,kind) if e['task']=='T01']
                starts = on_task('DOCK STARTED')
                if name == 'docking_missing':
                    assert len(starts)==len(on_task('DOCK FAILED'))==6 and not on_task('DOCK STOPPED') and not on_task('DOCKED')
                    assert len(on_task('REQUEUE'))==3 and len(on_task('HOME'))==3
                else:
                    cancelled,=on_task('CANCELLED'); begun,=starts; stopped,=on_task('DOCK STOPPED')
                    assert begun['t'] <= cancelled['t'] <= stopped['t'] < cancelled['t']+1
                    assert not on_task('DOCKED') and not on_task('SERVED')
                    assert [e['task'] for e in of(ev,'DOCKED')]==['T02'] and len(of(ev,'HOME'))==2
                assert not audit(ev, sorted(c['battery']))[0]
                # Plant old-version events after the job lost its owner. The
                # real audit (separate from the agent) must reject each.
                for event in ('DOCKED','DOCK STARTED'):
                    bad_ev = ev+[dict(starts[-1],event=event,t=ev[-1]['t']+.1)]
                    bad,_=audit(bad_ev,sorted(c['battery']))
                    assert any('without current ownership' in e for e in bad), (name,seed,event,bad)
        print(f"{name}: {len(seeds)} seeds as expected; seed {seeds[-1]}: {s['docked']} docked, {s['dock_failed']} given up, {s['done']} tasks done, end at {s['end_s']:.0f} s")


def cancelled_any_time():
    """The task is cancelled at some moment between leaving the bay and the end of the work: always one clear end, the robot gets home, no rule broken."""
    ends = []
    for at in range(10, 130, 6):
        c = scenarios.load('docking_one'); q = [{**c['tasks'][0], 'cancel': float(at)}]; _, ev, wrong, s = play('docking_one', 1, tasks=q); final = [e for e in of(ev, 'DONE', 'CANCELLED', 'FAILED') if e['task'] == 'T01']; end = [e['event'] for e in final]; assert not wrong and len(end) == 1 and end[0] != 'FAILED' and s['trips'] <= 1, (at, end, wrong); ends += end
        assert not of(ev,'DISABLED','FAULT') and len(of(ev,'HOME'))==min(1,len(of(ev,'START'))), (at,ev)
        if end[0]=='CANCELLED':
            assert not [e for e in of(ev,'DOCK STARTED','DOCKED') if e['t']>final[0]['t']], (at,end)
    assert ends.count('CANCELLED') > 8; print(f"cancelled at 20 moments: {ends.count('CANCELLED')} times cancelled, {ends.count('DONE')} times it was done already")


def no_camera_left():
    """R01, the only one with a camera, is dead: the task is closed with that reason instead of being offered for ever."""
    c = scenarios.load('docking_two'); ev, wrong, _ = sim.play(c['tasks'][:1], {'R02': 90, 'R03': 90}, seed=1, limit=900, dock=c['dock']); last = of(ev, 'UNREACHABLE', 'FAILED'); assert not wrong and last and last[-1]['code'] == 'NO CAMERA' and not of(ev, 'AWARD'), (wrong, last); print('no robot with a camera:', last[-1]['event'], last[-1]['why'])


if __name__ == '__main__':
    pure(); print('pure functions as they should be'); ownership_guards()
    if '--pure' not in sys.argv:
        scenes((1, 2, 3)); cancelled_any_time(); no_camera_left()
    print('docking: all checks passed')
