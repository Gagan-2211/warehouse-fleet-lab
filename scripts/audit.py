#!/usr/bin/env python3
"""Checks the rules of the market from the raw log alone (events.jsonl) and adds up the key figures. It shares only the price formula with the hub and the robots, not their bookkeeping.
Rules: every robot answers every auction; every bid is the sum of its parts and keeps the battery reserve; the best valid offer wins; a task has one owner at a time and every change of owner makes a new version;
the seconds worked by all owners add up to the seconds the task needed; a task counts as done once; nobody comes home below the reserve after a finished trip; every task ends;
nobody works at a docking station (config/docking.yaml) without having docked there itself, for this version of the task;
a task with a load (Phase 8) counts as done only after the load has gone from hand to hand without a gap and rests on the rails where it belongs (payload.ledger).
usage: audit.py RUN_DIR [...]   writes RUN_DIR/audit.json; exit code 0 = no rule broken
       audit.py --selftest      a clean made-up log must pass, and each planted breach must be caught"""
import json
import os
import sys

from market import B, points
from payload import ledger
from routes import DOCKS

FINAL = ('DONE', 'FAILED', 'CANCELLED')


def audit(ev, names):
    """(list of broken rules, key figures)"""
    bad, auctions, tasks, holds, away, out = [], {}, {}, {}, {}, set(); answer = []; n = dict.fromkeys(('late', 'expired', 'withdrawn', 'battery', 'nobody', 'silent', 'requeued', 'skipped', 'handovers', 'helpers', 'recoveries', 'refused', 'disabled', 'released', 'charged', 'docked', 'dock_failed'), 0); home = []
    free_soon = lambda k, i, t: any(x['event'] in ('HOME', 'ABORTED', 'CHARGED') and x['robot'] == k and x['t'] <= t+.5 for x in ev[i:i+60])      # two senders, one log: the message that it is free may be written down a moment later
    for i, e in enumerate(ev):
        x, k, q, t = e['event'], e['robot'], e.get('task'), e['t']; a = auctions.get(e.get('auction')); T = tasks.get(q)
        if x == 'TASK':
            tasks[q] = {'needs': e['service_s'], 'joint': e.get('joint_s', 0), 'version': 0, 'owner': None, 'work': 0.0, 'state': 'OPEN', 'kind': 'task', 'station': e.get('station'), 'docked': None, 'load': e.get('load')}
        elif x == 'ANNOUNCE':
            kind = e['type']
            if e['auction'] in auctions or any(b['open'] and b['by'] == e.get('by', '') for b in auctions.values()):
                bad.append(f"{t}: auction {e['auction']} opened while another one of {e.get('by', 'the hub')} was running")
            auctions[e['auction']] = {'task': q, 'type': kind, 'by': e.get('by', ''), 'open': True, 'bids': {}, 'passes': {}, 'out': set(), 'winner': None, 'whole': True}
            if kind == 'normal' and (T is None or T['owner'] or T['state'] in FINAL) or kind == 'handover' and (T is None or T['owner'] != e['by'] or T['version'] != e['version']):
                bad.append(f"{t}: {q} announced ({kind}) although it is {T and (T['owner'] or T['state'])}")
        elif x in ('BID', 'PASS'):
            if not a or not a['open'] or k in a['bids'] or k in a['passes'] or k == a['by']:
                bad.append(f'{t}: answer of {k} for {q} counted outside its auction or twice'); continue
            if x == 'PASS':
                a['passes'][k] = e['code']; n['battery'] += e['code'] == 'battery'; n['silent'] += e['code'] == 'silent'
                if e['code'] == 'battery' and e['raw']['worst_pct'] >= B['reserve_pct']:
                    bad.append(f'{t}: {k} left out because of its battery without need')
                continue
            if (k in holds or k in out or k in away and not (away[k] == 'charging' and a['type'] != 'normal')) and not free_soon(k, i, t):      # a charging robot may help others
                bad.append(f'{t}: {k} bid for {q} although it was not free')
            p = points(e['raw'])
            if abs(sum(p.values())-e['total']) > 2e-3 or any(abs(p[c]-e['parts'][c]) > 2e-3 for c in p):
                bad.append(f"{t}: {k}'s total {e['total']} is not the sum of its parts {sum(p.values()):.4f}")
            if e['raw']['worst_pct'] < B['reserve_pct']:
                bad.append(f'{t}: {k} bid although it could come home below the reserve')
            a['bids'][k] = e
        elif x in ('LATE', 'REPEATED'):
            n['late'] += x == 'LATE'
        elif x == 'SKIP':
            a['out'].add(k); n['skipped'] += 1; n['expired'] += 'expired' in e['why']
        elif x == 'WITHDRAWN':
            n['withdrawn'] += 1; a['out'].add(k); a['winner'] = None
        elif x == 'REFUSED':
            n['refused'] += 1
        elif x == 'AWARD':
            rest = sorted((b['total'] if e['policy'] == 'cost' else b['distance_m'], r) for r, b in a['bids'].items() if r not in a['out'])
            if not rest or rest[0][1] != k:
                bad.append(f'{t}: {q} went to {k}, best valid bid was {rest[:1]}')
            if a['type'] == 'normal' and k in a['bids'] and t > a['bids'][k]['expires']+.011:
                bad.append(f'{t}: {q} awarded on an expired bid of {k}')
            a['winner'] = k
        elif x == 'NOBODY':
            a['open'] = False; n['nobody'] += 1
        elif x == 'CLOSED':                                                     # broken off by the robot that asked, because its task was cancelled or handed over: not everybody had to answer
            if a and a['by'] == k and a['open']:
                a['open'] = a['whole'] = False
            else:
                bad.append(f"{t}: {k} closed auction {e.get('auction')}, which is not a running auction of its own")
        elif x in ('UNREACHABLE', 'REOPENED') and T:
            T['state'] = 'UNREACHABLE' if x == 'UNREACHABLE' else 'OPEN'
        elif x == 'OWNER':
            if T is None:                                                       # a job one robot made for another: help at a joint task, or recovery
                T = tasks[q] = {'needs': None, 'joint': 0, 'version': e['version']-1, 'owner': e['was'], 'work': 0.0, 'state': 'OPEN', 'kind': e['why']}
            if e['version'] != T['version']+1 or e['was'] != T['owner'] and T['kind'] == 'task':
                bad.append(f"{t}: {q} changed from {e['was']} (version {e['version']}), the log had {T['owner']} (version {T['version']})")
            if k and (k in holds or T['state'] in FINAL or k in out):
                bad.append(f"{t}: {q} given to {k}, which has {holds.get(k)}; task is {T['state']}")
            if holds.get(T['owner']) == q:
                del holds[T['owner']]
            T['version'], T['owner'] = e['version'], k or None
            if k:
                holds[k] = q
            for b in auctions.values():
                if e.get('corr') and b is auctions.get(e['corr']):
                    b['open'] = False; n[{'handover': 'handovers', 'assist': 'helpers', 'recovery': 'recoveries'}[b['type']]] += 1
        elif x == 'ACCEPT':
            if a:
                a['open'] = False; answer.append(e['after_s']) if 'after_s' in e else None
            away[k] = q
            if holds.get(k) != q or T['version'] != e['version']:
                bad.append(f'{t}: {k} confirmed {q}, which it did not have')
        elif x in ('DOCK STARTED', 'DOCKED'):
            if not T or T['owner'] != k or T['version'] != e['version'] or T['state'] in (*FINAL, 'UNREACHABLE') or k in out:
                bad.append(f"{t}: {k} {x.lower()} {q} without current ownership of an unfinished task")
            elif x == 'DOCKED':
                T['docked'] = k, e['version']; T['pad'] = e.get('station'); n['docked'] += 1
        elif x == 'HANDLING' and e['at'] in DOCKS and (not T or T['docked'] != (k, e['version']) or T['pad'] != e['at']):
            bad.append(f"{t}: {k} works its fork at {e['at']} for {q} without having docked there")
        elif x in ('DOCK FAILED', 'DOCK STOPPED'):
            n['dock_failed'] += x == 'DOCK FAILED'
        elif x in ('START', 'ARRIVED', 'SERVED') and T and e.get('version') == T['version'] and T['owner'] == k:
            T[x] = t
            if x == 'SERVED' and T.get('station') in DOCKS and T['docked'] != (k, T['version']):
                bad.append(f"{t}: {k} worked at {T['station']} for {q} without having docked")
            if x == 'SERVED' and T['kind'] == 'task':
                T['by'] = k
                if 'ARRIVED' not in T or t-T['ARRIVED'] < e['served_s']-.35:
                    bad.append(f"{t}: {k} says it worked {e['served_s']} s at {q} but was there for {t-T.get('ARRIVED', t):.1f} s")
        elif x == 'LONGER':
            T['needs'] = e['needed_s']
        elif x == 'DONE':
            if T['state'] in FINAL or T['owner'] != k:
                bad.append(f"{t}: {q} counted as done by {k}; it was {T['state']}, owner {T['owner']}")
            if T['kind'] == 'task' and not T.get('load') and (abs(sum(s for _, s in e['worked'])-T['needs']) > .35 or T.get('by') != k):
                bad.append(f"{t}: {q} needed {T['needs']} s of work, the log shows {e['worked']}")
            T['state'] = 'DONE'; holds.pop(k, None)
        elif x == 'REQUEUE':
            n['requeued'] += 1; T['state'] = 'OPEN'
        elif x in ('FAILED', 'CANCELLED'):
            if T:
                T['late'] = e.get('code') == 'TIME LIMIT'; T['state'] = x; o = T['owner']
                if holds.get(o) == q:
                    del holds[o]
            for b in auctions.values():                                         # cancelled in the middle of its auction: not everybody had to answer
                if b['task'] == q and b['open']:
                    b['open'] = b['whole'] = False
        elif x == 'RELEASED':
            n['released'] += 1
        elif x == 'HOME':
            away.pop(k, None); out.discard(k); home.append((e['pct'], k, e.get('task')))
            if e.get('real_pct', e['pct']) < B['reserve_pct']:                    # real_pct: only written when the robot had to guess
                bad.append(f"{t}: {k} came home from {e.get('task')} with {e.get('real_pct', e['pct'])} %, below the reserve")
        elif x == 'ABORTED':
            away.pop(k, None)
        elif x == 'DISABLED':
            n['disabled'] += 1; out.add(k)
            if e.get('closes') in auctions and auctions[e['closes']]['by'] == k:      # it says itself that it broke off its own auction; without that the auction counts as open
                auctions[e['closes']]['open'] = False
        elif x == 'FAULT' and k:
            out.add(k); away.pop(k, None); holds.pop(k, None)
        elif x == 'CHARGE':
            if e['pct'] >= B['charge_to_pct']:
                bad.append(f"{t}: {k} charges although it is full, {e['pct']} %")
            away[k] = 'charging'; n['charged'] += 1
        elif x == 'CHARGED':
            away.pop(k, None)
    for i, a in auctions.items():
        if a['open'] and a['by'] not in out and not (a['by'] and ev[-1]['t']-next(e['t'] for e in ev if e.get('auction') == i) < 10):
            bad.append(f'auction {i} never ended')
        if a['whole'] and not a['open'] and set(a['bids']) | set(a['passes']) != set(names)-{a['by']}:
            bad.append(f"auction {i}: no word about {sorted(set(names)-{a['by']}-set(a['bids'])-set(a['passes']))}")
    for q, T in sorted(tasks.items()):
        if T['kind'] == 'task' and (T['state'] not in (*FINAL, 'UNREACHABLE') or T.get('late')):
            bad.append(f"{q} was never settled, last state {T['state']}, owner {T['owner']}"+(', closed only because the run ended' if T.get('late') else ''))
    if any(e['event'] == 'LOADS' for e in ev):
        more, figures = ledger(ev); bad += more; n.update(figures)
    ended = [a for a in auctions.values()]; return bad, {'auctions': len(ended), 'peer_auctions': sum(a['type'] != 'normal' for a in ended), 'bids': sum(len(a['bids']) for a in ended), 'answer_s': {'mean': round(sum(answer)/len(answer), 3), 'max': max(answer)} if answer else None, 'lowest_home_pct': min(home)[0] if home else None, **n}


def selftest():
    raw = {'travel_s': 60, 'service_s': 6, 'home_s': 54, 'waiting_s': 0, 'error_m': .02, 'energy_kJ': 5, 'before_pct': 90, 'after_pct': 77, 'worst_pct': 70}

    def log(fault=None):
        def bid(k, extra=0, a=1, q='T1', t=1.1):
            r = {**raw, 'travel_s': 60+extra}; return {'t': t, 'event': 'BID', 'robot': k, 'auction': a, 'task': q, 'total': sum(points(r).values()), 'parts': points(r), 'raw': r, 'distance_m': 20+extra, 'expires': 5.0}
        no = lambda k, a=1, q='T1': {'t': 1.1, 'event': 'PASS', 'robot': k, 'auction': a, 'task': q, 'code': 'busy', 'reason': ''}
        ev = [{'t': 1, 'event': 'TASK', 'robot': '', 'task': 'T1', 'service_s': 10}, {'t': 1, 'event': 'ANNOUNCE', 'robot': '', 'auction': 1, 'type': 'normal', 'task': 'T1'}, bid('R01'), bid('R02', 6), no('R03'),
              {'t': 1.2, 'event': 'AWARD', 'robot': 'R01', 'auction': 1, 'task': 'T1', 'policy': 'cost'}, {'t': 1.2, 'event': 'OWNER', 'robot': 'R01', 'task': 'T1', 'version': 1, 'was': None, 'why': 'award'}, {'t': 1.3, 'event': 'ACCEPT', 'robot': 'R01', 'auction': 1, 'task': 'T1', 'version': 1, 'after_s': .3},
              {'t': 2, 'event': 'START', 'robot': 'R01', 'task': 'T1', 'version': 1}, {'t': 60, 'event': 'ARRIVED', 'robot': 'R01', 'task': 'T1', 'version': 1},
              {'t': 64, 'event': 'ANNOUNCE', 'robot': 'R01', 'by': 'R01', 'auction': 'R01-H1', 'type': 'handover', 'task': 'T1', 'version': 1}, {**bid('R02', a='R01-H1'), 't': 64.1}, {**no('R03', 'R01-H1'), 't': 64.1}, {'t': 64.2, 'event': 'AWARD', 'robot': 'R02', 'auction': 'R01-H1', 'task': 'T1', 'policy': 'cost'},
              {'t': 64.3, 'event': 'OWNER', 'robot': 'R02', 'task': 'T1', 'version': 2, 'was': 'R01', 'why': 'handover', 'corr': 'R01-H1'}, {'t': 64.4, 'event': 'ACCEPT', 'robot': 'R02', 'auction': 'R01-H1', 'task': 'T1', 'version': 2}, {'t': 100, 'event': 'HOME', 'robot': 'R01', 'task': 'T1', 'pct': 25}, {'t': 120, 'event': 'ARRIVED', 'robot': 'R02', 'task': 'T1', 'version': 2},
              {'t': 126, 'event': 'SERVED', 'robot': 'R02', 'task': 'T1', 'version': 2, 'served_s': 6}, {'t': 126, 'event': 'DONE', 'robot': 'R02', 'task': 'T1', 'worked': [['R01', 4], ['R02', 6]]}, {'t': 180, 'event': 'HOME', 'robot': 'R02', 'task': 'T1', 'pct': 60}]
        at = lambda name, k: next(i for i, e in enumerate(ev) if e['event'] == name and e['robot'] == k)
        ev += [{'t': 190, 'event': 'ANNOUNCE', 'robot': 'R03', 'by': 'R03', 'auction': 'R03-A1', 'type': 'assist', 'task': 'T9+H1', 'version': 1}, {'t': 191, 'event': 'DISABLED', 'robot': 'R03', 'task': None, 'pct': 50, 'closes': 'R03-A1'},
               {'t': 192, 'event': 'ANNOUNCE', 'robot': 'R03', 'by': 'R03', 'auction': 'R03-R2', 'type': 'recovery', 'task': 'REC-R03-2', 'version': 1}, {'t': 192.2, 'event': 'NOBODY', 'robot': 'R03', 'auction': 'R03-R2', 'type': 'recovery', 'task': 'REC-R03-2', 'reasons': {}}]
        for i, q, z in ((-3, 'R03-A1', 'T9+H1'), (-1, 'R03-R2', 'REC-R03-2')):
            ev[i:i] = [{**no(k, q, z), 't': ev[i-1]['t']+.1} for k in ('R01', 'R02')]
        if fault in ('not docked', 'docked'):                                    # 'docked' is no fault, see below
            ev[0]['station'] = next(iter(DOCKS)); i = at('ARRIVED', 'R02'); ev[i:i] = [{'t': 119, 'event': 'DOCKED', 'robot': 'R02', 'task': 'T1', 'version': 2}] if fault == 'docked' else []
        if fault == 'broken off unsaid':
            del ev[at('DISABLED', 'R03')]['closes']
        if fault == "closes another's":
            ev[at('DISABLED', 'R03')]['robot'] = 'R02'
        if fault == "closed another's auction":
            ev[at('NOBODY', 'R03')].update(event='CLOSED', robot='R01')
        if fault == 'reopened and left':
            del ev[at('SERVED', 'R02'):]; ev += [{'t': 200, 'event': 'UNREACHABLE', 'robot': '', 'task': 'T1'}, {'t': 210, 'event': 'REOPENED', 'robot': '', 'task': 'T1'}]
        if fault == 'charged when full':
            ev.append({'t': 200, 'event': 'CHARGE', 'robot': 'R01', 'pct': 80.1})
        if fault == 'wrong winner':
            for i in (5, 6, 7):
                ev[i]['robot'] = 'R02'
        if fault == 'busy bidder':
            ev[9:9] = [{'t': 30, 'event': 'TASK', 'robot': '', 'task': 'T2', 'service_s': 6}, {'t': 30, 'event': 'ANNOUNCE', 'robot': '', 'auction': 2, 'type': 'normal', 'task': 'T2'}, bid('R01', a=2, q='T2', t=30.1)]
        if fault == 'wrong sum':
            ev[2]['total'] -= .3
        if fault == 'silent robot':
            del ev[4]
        if fault == 'expired bid':
            ev[2]['expires'] = 1.15
        if fault == 'below reserve':
            ev[2]['raw']['worst_pct'] = 15
        if fault == 'work lost':
            ev[at('DONE', 'R02')]['worked'] = [['R02', 6]]
        if fault == 'work claimed':
            ev[at('ARRIVED', 'R02')]['t'] = 125
        if fault == 'done twice':
            ev.insert(-1, dict(ev[at('DONE', 'R02')]))
        if fault == 'old owner finishes':
            ev[at('DONE', 'R02')]['robot'] = 'R01'
        if fault == 'version skipped':
            ev[at('OWNER', 'R02')]['version'] = 3
        if fault == 'home too low':
            ev[at('HOME', 'R01')]['pct'] = 18
        if fault == 'never settled':
            del ev[at('SERVED', 'R02'):]
        return audit(ev, ['R01', 'R02', 'R03'])[0]
    assert not log(), log(); assert not log('docked'), log('docked'); faults = ('not docked', 'wrong winner', 'busy bidder', 'wrong sum', 'silent robot', 'expired bid', 'below reserve', 'work lost', 'work claimed', 'done twice', 'old owner finishes', 'version skipped', 'home too low', 'never settled', 'broken off unsaid', "closes another's", 'charged when full', "closed another's auction", 'reopened and left')
    for f in faults:
        assert log(f), f; print(f'{f:18} caught: {log(f)[0]}')
    print(f'self-test passed: a clean log with a handover, and {len(faults)} planted breaches')


if __name__ == '__main__':
    if sys.argv[1] == '--selftest':
        selftest(); sys.exit()
    code = 0
    for d in sys.argv[1:]:
        ev = [json.loads(ln) for ln in open(d+'/events.jsonl')]; bad, sums = audit(ev, sorted(json.load(open(d+'/controllers.json')))); json.dump({'result': 'FAIL' if bad else 'PASS', 'broken_rules': bad, **sums}, open(d+'/audit.json', 'w'), indent=1); code |= bool(bad)
        print(os.path.basename(d.rstrip('/')), 'auction rules', 'FAIL' if bad else 'PASS', sums, *bad, sep='\n  ')
    sys.exit(code)
