#!/usr/bin/env python3
"""Checks what the dashboard says, on a made-up log of a few lines: why somebody won, where the loads are, the decisions in words. Starts nothing, needs no simulator.
usage: test_board.py"""
import ast
import json
import re
import tempfile

import dashboard
from board import PARTS, Board, says, why

bad = []


def check(name, ok, got=''):
    print('ok  ' if ok else 'FAIL', name, '' if ok else got); bad.extend([] if ok else [name])


def bid(total, way, **parts):
    return {'total': total, 'distance_m': way, 'eta_s': way*2, 'parts': {p: parts.get(p, 0.0) for p, _ in PARTS}}


def board(rows, policy='cost'):
    """A run folder with these events, one per second, read like a real one."""
    with tempfile.TemporaryDirectory() as run:
        json.dump({'title': 'made up', 'policy': policy, 'battery': {'R01': 90, 'R02': 80, 'R03': 70}, 'tasks': [{'id': 'T1', 'due': None}, {'id': 'T2', 'due': 100}]}, open(run+'/scenario.json', 'w'))
        json.dump({k: {'controller': c} for k, c in (('R01', 'mpc'), ('R02', 'lqr'), ('R03', 'stanley'))}, open(run+'/controllers.json', 'w'))
        open(run+'/events.jsonl', 'w').write(''.join(json.dumps({'t': 10.0+i, 'event': x, 'robot': k, **m})+'\n' for i, (x, k, m) in enumerate(rows)))
        return Board(run).at()


near, far, third = bid(4.0, 30, travel=3.0, waiting=1.0), bid(4.5, 20, travel=3.7, waiting=.8), bid(3.0, 10, travel=3.0)
A = {'winner': 'R01', 'policy': 'cost', 'bids': {'R01': near, 'R02': far}, 'out': {}}
s = why(A); check('second best with the parts that decided, also the part against the winner', s == 'Next is R02: 4.50 points against 4.00. R01 is cheaper in travel (0.70), but dearer in waiting (0.20).', s)
s = why({**A, 'bids': {**A['bids'], 'R03': third}, 'out': {'R03': 'cannot leave its bay'}}); check('a robot that could not go is not called second', s.startswith('Next is R02'), s)
s = why({**A, 'bids': {**A['bids'], 'R03': third}}); check('a better bid that was not chosen is not hidden', 'R03 asked for less' in s and 'no reason' in s, s)
s = why({**A, 'bids': {**A['bids'], 'R03': third}}, ['R03']); check('the second robot of a joint task is named', s.startswith('Next is R02') and 'R03 is kept' in s, s)
s = why({**A, 'winner': 'R02', 'policy': 'nearest'}); check('nearest robot: only the way is given as the reason', s == 'Next is R01: 30 m of way against 20 m. Only the way counts under this rule.', s)
s = why({**A, 'bids': {'R01': near}}); check('a single bid', s == 'No other robot with a bid could go.', s)
check('no winner, no reason', why({**A, 'winner': None}) == '')

N = {'task': 'T1', 'version': 1, 'load': 'KLT-1'}
R = [('LOADS', '', {'at': {'KLT-1': 'RCV-1D', 'KLT-2': 'DSP-1D'}}), ('READY', '', {}), ('TASK', '', {'task': 'T1', 'station': 'RCV-1D', 'to': 'STO-A1E', 'kind': 'move_load', 'priority': 2, 'load': 'KLT-1'}), ('TASK', '', {'task': 'T2', 'station': 'PCK-1', 'kind': 'pick_order', 'priority': 1}),
     ('ANNOUNCE', '', {'auction': 1, 'type': 'normal', 'task': 'T1', 'station': 'RCV-1D', 'kind': 'move_load'}), ('BID', 'R01', {'auction': 1, 'type': 'normal', 'task': 'T1', **near}), ('PASS', 'R02', {'auction': 1, 'type': 'normal', 'task': 'T1', 'code': 'skill', 'reason': 'has no fork'}),
     ('AWARD', 'R01', {'auction': 1, 'type': 'normal', 'task': 'T1', 'station': 'RCV-1D', 'policy': 'cost', 'value': 4.0, 'bids': 1}), ('OWNER', 'R01', {'task': 'T1', 'version': 1, 'was': None, 'why': 'award'}), ('START', 'R01', {'task': 'T1', 'station': 'RCV-1D'}), ('ARRIVED', 'R01', {'task': 'T1', 'station': 'RCV-1D'}),
     ('HANDLING', 'R01', {**N, 'at': 'RCV-1D', 'what': 'take'})]
L = [('LOADED', 'R01', {**N, 'at': 'RCV-1D', 'kg': 5.0})]; P = [('HANDLING', 'R01', {**N, 'at': 'STO-A1E', 'what': 'set'}), ('PLACED', 'R01', {**N, 'at': 'STO-A1E', 'kg': 5.0})]
one = lambda d: d['loads'][0]
d = board(R); q = one(d); check('while the fork works the load is still at its place', (q['place'], q['robot'], q['state'], q['task'], q['to']) == ('RCV-1D', '', 'is being taken', 'T1', 'STO-A1E') and d['robots']['R01']['hand'] == 'KLT-1', q)
check('the other load is untouched', d['loads'][1]['place'] == 'DSP-1D' and d['loads'][1]['task'] == '', d['loads'][1])
check('who did not bid, and why', d['auction']['passes'] == {'R02': 'has no fork'} and d['auction']['why'] == 'No other robot with a bid could go.', d['auction'])
d = board(R+L); q = one(d); check('on the robot after LOADED, task under way again', (q['place'], q['robot']) == ('', 'R01') and d['robots']['R01']['cargo'] == 'KLT-1' and d['tasks'][0]['state'] == 'UNDER WAY', (q, d['tasks'][0]))
q = one(board(R+L+[('LOAD REFUSED', 'R01', {**N, 'at': 'RCV-1D', 'what': 'LOADED', 'why': 'old token'})])); check('a message the books refuse moves nothing', (q['place'], q['robot']) == ('RCV-1D', '') and 'refuse' in q['state'], q)
q = one(board(R+L+P)); check('set down is not yet delivered', q['place'] == 'STO-A1E' and 'not confirmed' in q['state'], q)
d = board(R+L+P+[('DONE', 'R01', {'task': 'T1', 'load': 'KLT-1', 'took_s': 90.0, 'late': False, 'rails': True})]); q = one(d); check('delivered only after DONE', 'confirmed' in q['state'] and 'not' not in q['state'] and q['task'] == '' and d['kpi']['done'] == 1, q)
q = one(board(R+L+[('LOAD LOST', 'R01', {'load': 'KLT-1', 'task': 'T1', 'place': 'A1.F', 'why': 'the deck is empty'})])); check('a lost load is with nobody', (q['place'], q['robot']) == ('A1.F', '') and 'lost' in q['state'], q)
d = board(R+[('HANDLING FAILED', 'R01', {**N, 'at': 'RCV-1D', 'what': 'take', 'why': 'nothing on the rails'}), ('UNREACHABLE', '', {'task': 'T1', 'station': 'RCV-1D', 'code': 'HANDLING', 'why': 'tried twice'})]); check('a task put aside keeps its reason', d['tasks'][0]['code'] == 'HANDLING' and d['log'][0]['text'] == 'T1 is put aside (HANDLING): tried twice', d['log'][0])
check('decisions newest first, bids and other small print left out', d['log'][1]['text'] == 'R01 could not take KLT-1 at RCV-1D: nothing on the rails' and len(d['log']) <= 14 and not any('BID' in e['text'] for e in d['log']), d['log'])
check('a field missing in the log shows as ?', says({'event': 'LOADED', 'robot': 'R01', 'load': 'KLT-1'}) == 'R01 has KLT-1 on its deck, weighed ? kg' and says({'event': 'BID', 'robot': 'R01'}) is None)
d = board([r for r in R if r[0] not in ('LOADS', 'HANDLING')]); check('a run without loads', d['loads'] == [] and d['robots']['R01']['cargo'] == '')
check('the page has a place for everything', all(f'id="{i}"' in dashboard.PAGE for i in ('why', 'loads', 'log')))
# The actual browser page maps these two Fix11 reasons, not just its log.
aside_js = re.search(r'ASIDE=(\{[^}]+\})', dashboard.PAGE).group(1)
# The page uses both quoted and bare JavaScript object keys. Quote the
# latter for the read-only Python literal parser, without changing the page.
aside = ast.literal_eval(re.sub(r'([,{])([A-Z][A-Z_]*):', r"\1'\2':", aside_js))
for code, expected in (('NO CAMERA', 'no working robot has a camera'), ('NO FORK', 'no working robot has a fork')):
    d = board(R+[('UNREACHABLE', '', {'task': 'T1', 'station': 'RCV-1D', 'code': code, 'why': expected})])
    check('skill-unavailable task retains reason '+code, d['tasks'][0]['code'] == code and expected in d['log'][0]['text'] and aside.get(code) == expected, (d['tasks'][0], d['log'][0], aside.get(code)))
print('FAILED: '+', '.join(bad) if bad else 'all fine'); raise SystemExit(bool(bad))
