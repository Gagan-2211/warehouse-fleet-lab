#!/usr/bin/env python3
"""Direct messages from robot to robot, and what the robots know about hazards. No ROS in here.
Mail: every message has a number, sender, one receiver, a context (corr), a time and an expiry. The receiver acknowledges it; without an acknowledgement it is sent again until it expires.
A message that arrives twice is acknowledged twice and handled once; one that arrives after its expiry is acknowledged and ignored.
Hazards: records with a version. Only a higher version of the same hazard changes anything, so the order in which messages arrive does not matter.
Run this file for a self-check over a line that loses, delays, doubles and reorders messages."""
import numpy as np

AGAIN = .4                         # s until an unacknowledged message is repeated for the first time; then half as long again each time


class Mail:
    """send(message): puts it on the line. note(how, message): for the log; how is sent, repeated, got, twice, too late, acknowledged, given up."""

    def __init__(self, k, send, note):
        self.k, self.send, self.note = k, send, note; self.seq = 0; self.open, self.seen = {}, set()

    def post(self, t, to, what, corr, life=8.0, **body):
        self.seq += 1; m = {'type': 'peer', 'from': self.k, 'to': to, 'what': what, 'corr': corr, 'seq': self.seq, 't': round(t, 2), 'expires': round(t+life, 2), **body}
        self.open[self.seq] = [m, t+AGAIN, AGAIN]; self.note('sent', m); self.send(m)

    def tick(self, t):
        for n, (m, due, wait) in list(self.open.items()):
            if t > m['expires']:
                del self.open[n]; self.note('given up', m)
            elif t >= due:
                self.open[n] = [m, t+wait*1.5, wait*1.5]; self.note('repeated', m); self.send(m)

    def hear(self, m, t):
        """The message if it is new and for this robot, else None."""
        if m['to'] != self.k:
            return None
        if m['what'] == 'ACK':
            if self.open.pop(m['ack'], None):
                self.note('acknowledged', m)
            return None
        self.send({'type': 'peer', 'from': self.k, 'to': m['from'], 'what': 'ACK', 'ack': m['seq'], 'corr': m['corr'], 't': round(t, 2)}); key = m['from'], m['seq']
        if key in self.seen:
            self.note('twice', m); return None
        self.seen.add(key)
        if t > m['expires']:
            self.note('too late', m); return None
        self.note('got', m); return m

    def forget(self, corr):
        """This matter is settled: stop repeating messages about it."""
        self.open = {n: v for n, v in self.open.items() if v[0]['corr'] != corr}


class Hazards(dict):
    """id -> newest record {id, version, state: active or cleared, kind, box: [x0, y0, x1, y1], source, confidence, t, expires, by}"""

    def merge(self, h):
        """True if this changed anything."""
        old = self.get(h['id'])
        if old and old['version'] >= h['version']:
            return False
        self[h['id']] = h; return True

    def active(self, t):
        return [h for h in self.values() if h['state'] == 'active' and t < h['expires']]


def apart(xy, box):
    """Distance of points to a box on the floor; 0 inside."""
    x0, y0, x1, y1 = box; return np.hypot(np.maximum(0, np.maximum(x0-xy[..., 0], xy[..., 0]-x1)), np.maximum(0, np.maximum(y0-xy[..., 1], xy[..., 1]-y1)))


if __name__ == '__main__':
    import heapq
    import random
    for seed in range(200):
        rng = random.Random(seed); line, n, got, notes, t, loss = [], 0, [], [], 0.0, rng.choice((0, .2, .5))

        def put(m):
            global n
            for _ in range(rng.choice((1, 1, 2))):
                n += 1
                if rng.random() >= loss:
                    heapq.heappush(line, (t+rng.uniform(0, 1.5), n, dict(m)))
        a, b = Mail('A', put, lambda how, m: notes.append(how)), Mail('B', put, lambda how, m: notes.append(how))
        while t < 30:
            t += .05
            if t < 5 and rng.random() < .1:
                a.post(t, 'B', 'X', 'c', life=20, value=a.seq)
            a.tick(t); b.tick(t)
            while line and line[0][0] <= t:
                m = heapq.heappop(line)[2]; r = {'A': a, 'B': b}[m['to']].hear(m, t)
                if r:
                    got.append(r['value'])
        assert sorted(got) == list(range(a.seq)) and not a.open, (seed, loss, a.seq, sorted(got), a.open)
    h = Hazards(); v = lambda n, s='active': {'id': 'T', 'version': n, 'state': s, 'expires': 9}; assert [h.merge(v(1)), h.merge(v(1)), h.merge(v(3, 'cleared')), h.merge(v(2))] == [True, False, True, False] and not h.active(0)
    assert apart(np.array([[0, 0], [2, 1], [1.5, 1.5]]), (1, 1, 2, 2)).round(3).tolist() == [1.414, 0, 0]
    print('200 lines with losses up to 50 %, doubled and overtaking messages: every message handled exactly once; hazard versions merge in any order')
