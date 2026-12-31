#!/usr/bin/env python3
"""Hand-made messages for the real hub class. Auctions: equal bids, expired bids, no confirmation, a robot that bids although it has a task. Change of owner: old versions, strangers, the same request twice, two robots wanting the same helper, a late report of the old owner. No simulator. usage: test_rules.py"""
from market import A, Agent, Hub, Mission
from routes import route
from scenarios import task

NAMES = ('R01', 'R02', 'R03', 'R04'); BAY = {k: f'CHG-0{k[2]}' for k in NAMES}; won = lambda log, q='T01': [k for e, k, kw in log if e == 'ACCEPT' and kw['task'] == q]; skipped = lambda log: {(k, kw['why']) for e, k, kw in log if e in ('SKIP', 'WITHDRAWN')}


class Play:
    """The hub and four robots that say what they are told to say."""
    def __init__(self, tasks, policy='cost'):
        self.log, self.sent, self.held, self.t, self.no = [], [], {}, 0.0, 0; self.hub = Hub(NAMES, tasks, policy, self.sent.append, lambda e, k='', **kw: self.log.append((e, k, kw))); self.hub.start(0.0)

    def say(self, k, what, **kw):
        self.no += what == 'event'; seen = len(self.sent); self.hub.hear({'type': what, 'robot': k, **({'no': self.no} if what == 'event' else {}), **kw}, self.t); return self.sent[seen:]

    def step(self, totals={}, order=NAMES, expired=(), silent=(), busy=()):
        self.t = round(self.t+.1, 2)
        for k in NAMES:
            m = {'at': self.t, 'state': 'IDLE', 'pct': 90.0, 'task': None, 'mission': None}
            self.say(k, 'state', **(m if k not in self.held else {**m, 'state': 'RESERVED', 'task': self.held[k][0], 'mission': 1, 'version': self.held[k][1], 'rev': 0, 'i': 0, 'done': 0, 'left': False, 'busy': False, 'cap': None, 'slack': None, 'served': 0.0}))
        seen = len(self.sent); self.hub.tick(self.t)
        for m in self.sent[seen:]:
            if m['type'] == 'announce':
                for k in order:
                    if k in totals and (k not in self.held or k in busy):
                        self.say(k, 'bid', auction=m['auction'], task=m['task'], total=totals[k], parts={}, raw={}, distance_m=totals[k], eta_s=1, expires=self.t-1 if k in expired else self.t+A['valid_s'], key=route(BAY[k], m['station']).key)
        for m in [m for m in self.sent[seen:] if m['type'] == 'award' and m['robot'] not in silent]:
            self.held[m['robot']] = m['task'], m['version']; self.say(m['robot'], 'accept', auction=m['auction'], task=m['task'], version=m['version'], mission=1)
        return self


def auction(totals, order=NAMES, policy='cost', **kw):
    p = Play([task('T01', 'RCV-2', .5), task('T02', 'TRN-1', 6.0)], policy)
    while p.t < 12:
        p.step(totals, order, **kw)
    return p.log


three = {'R01': 1.0, 'R02': 2.0, 'R03': 3.0}
for order in (('R01', 'R02', 'R03'), ('R03', 'R02', 'R01'), ('R02', 'R03', 'R01')):
    for policy in ('cost', 'nearest'):
        assert won(auction({'R01': 3.0, 'R02': 2.0, 'R03': 2.0}, order, policy)) == ['R02'], 'equal bids: the lower robot number, whatever arrives first'
log = auction(three, expired=('R01',)); assert won(log) == ['R02'] and ('R01', 'bid expired') in skipped(log), 'an expired bid must not win'
log = auction(three, silent=('R01',)); assert won(log) == ['R02'] and ('R01', 'did not confirm the award') in skipped(log), 'no confirmation: the next best gets it'
log = auction(three, busy=('R01',)); assert won(log) == ['R01'] and won(log, 'T02') in (['R02'], ['R03']) and ('R01', 'robot no longer free') in skipped(log), 'a robot with a task cannot win a second one, even if it bids'

# R01 has T01 (version 1) and R04 has T02. Then requests for a change of owner come in.
p = Play([task('T01', 'RCV-2', .5, service_s=30), task('T02', 'TRN-1', .6)]); totals = {'R01': 1.0, 'R04': 1.5}
while len(p.held) < 2 and p.t < 12:
    p.step(totals)
v = p.held['R01'][1]; ask = lambda corr, frm, to, version, left=20.0, served=10.0, n=1, job='T01', station='RCV-2': p.say(frm, 'commit', **{'corr': corr, 'try': n, 'kind': 'handover', 'task': job, 'version': version, 'to': to, 'left_s': left, 'served_s': served, 'station': station, 'key': route(BAY[to], station).key, 'joint_s': 0.0, 'pair': None}); owners = lambda q='T01': [(k, kw['version']) for e, k, kw in p.log if e == 'OWNER' and kw['task'] == q]; q = p.hub.tasks['T01']
assert owners() == [('R01', v)]
assert ask('R01-H1', 'R01', 'R02', v-1)[-1]['type'] == 'refused' and owners() == [('R01', v)], 'a request with an old version changes nothing'
assert ask('R03-H1', 'R03', 'R02', v)[-1]['type'] == 'refused' and owners() == [('R01', v)], 'only the owner can hand a task over'
no = ask('R01-H0', 'R01', 'R02', v)[-1]; assert no['type'] == 'refused' and 'cannot leave its bay' in no['why'] and owners() == [('R01', v)], 'a robot whose way out is taken does not get the task'
p.hub.floor.advance = lambda *a: None                                           # from here on traffic is not the subject
first = ask('R01-H2', 'R01', 'R02', v)[-1]; assert first['type'] == 'owner' and first['to'] == 'R02' and first['left_s'] == 20.0 and owners()[-1] == ('R02', v+1)
again = ask('R01-H2', 'R01', 'R02', v)[-1]; assert again == first and len(owners()) == 2 and q['work'] == [['R01', 10.0]], 'the same request twice: one change, one entry of work, the same answer'
assert ask('R04-H1', 'R04', 'R02', p.held['R04'][1], job='T02', station='TRN-1')[-1]['type'] == 'refused' and owners('T02')[-1][0] == 'R04', 'two robots want the same helper: the first gets it'
p.say('R01', 'event', event='SERVED', data={'station': 'RCV-2', 'task': 'T01', 'version': v, 'served_s': 30.0}); assert q['state'] != 'DONE' and q['work'] == [['R01', 10.0]], 'a late report of the old owner earns nothing'
p.held['R02'] = 'T01', v+1; p.say('R02', 'accept', auction='R01-H2', task='T01', version=v+1, mission=1); done = {'station': 'RCV-2', 'task': 'T01', 'version': v+1, 'served_s': 20.0}; p.say('R02', 'event', event='SERVED', data=done); p.no -= 1; p.say('R02', 'event', event='SERVED', data=done); p.say('R02', 'event', event='SERVED', data=done)
assert q['state'] == 'DONE' and q['work'] == [['R01', 10.0], ['R02', 20.0]] and sum(e == 'DONE' for e, _, _ in p.log) == 1, 'finished once, with the seconds of both, although the report came three times'
assert ask('R02-H1', 'R02', 'R03', v+1)[-1]['type'] == 'refused', 'a finished task cannot be handed over'

# An empty battery moves nothing: no first drive order, and a stop if the robot is on its way, even on the last steps into its own bay (the stop at the reserve ends 0.3 m before it).
r = route('CHG-01', 'RCV-2')
for kJ, end, ordered, stopped in ((8.2, None, 1, 0), (0.0, None, 0, 0), (8.0, r.last, 0, 0), (0.0, r.last, 0, 1)):
    orders, stops = [], []; a = Agent('R01', 90.0, lambda m: None, lambda m, e: orders.append(e), lambda: stops.append(1)); m = a.m = Mission(1, 'task', {'task': 'T01', 'version': 1, 'station': 'RCV-2', 'left_s': 10}, r, 0.0); a.state = 'BUSY'; m.done, m.sec, m.i, m.auth, m.end, m.busy, m.finished, a.kJ, a.real_kJ = 1, len(r.sec)-1, r.last-2, r.last, end, end is not None, True, kJ, kJ; a.pose = (*r.xy[m.i], r.yaw[m.i]); a.tick(1.0); a.tick(1.1)
    assert (len(orders), len(stops)) == (ordered, stopped), ('empty battery', kJ, end, orders, stops, a.state)
print('PASS: equal bids go to the lower robot number in any order of arrival; expired bids, unconfirmed awards and bids of busy robots do not win.\nPASS: a task changes hands once per request; old versions, strangers, taken helpers and finished tasks are refused; repeated and late reports are not counted\nPASS: with 0 % battery a robot gives no drive order, and stops if it was driving')
