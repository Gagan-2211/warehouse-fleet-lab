#!/usr/bin/env python3
"""Floor reservations: a robot may only drive on floor it has reserved.

1. A reservation runs from the robot to a hold line ahead. Hold lines are never inside a gate or junction, so nobody stops there.
2. Two reservations never come closer than `sep` (path to path), and a gate belongs to one robot at a time.
3. A reservation is granted only if, afterwards, the robots could still all finish by moving one at a time. That rules out deadlock.
Robots release the floor behind them as they move. Positions come from each robot's own localisation, never from the simulator.
New in Phase 4: a robot gets a new route while the others drive (set), and a broken robot keeps its floor for good (broken).
New in Phase 5: the part of a route beyond the reserved floor can be exchanged (swap) and reserved floor given back (shorten), both under rule 3. A robot that tows another one keeps more distance (wide)
and holds floor for both (trailer); the two are allowed close to each other (pair) and nobody else is.
Run this file for a randomised self-check of the rule itself (no simulator)."""
import functools
import sys

import numpy as np
from scipy.spatial.distance import cdist

from routes import AXLES, STEP, Route, place

S = 2                              # the pair tables use every second path sample
ASK, BACK = round(2.0/STEP), round(0.2/STEP)       # ask for more floor 2 m before the reservation ends; keep 0.2 m behind the robot
TRAIL = round((AXLES+.15)/STEP)     # floor behind a tower that the towed robot takes up
WIDER = 0.15                       # m more separation for two coupled robots: the towed one swings out by up to 6 cm and its position is known less well


_memo = {}


def near(a, b, sep):
    """Which samples of route a and route b are closer together than sep? As a table of yes and no, and as running totals for touch()."""
    k = a.key, b.key, sep
    if k not in _memo:
        if len(_memo) > 1500:
            _memo.clear()
        m = cdist(a.xy[::S], b.xy[::S]) < sep; c = np.zeros((m.shape[0]+1, m.shape[1]+1), np.int32); c[1:, 1:] = m.cumsum(0, np.int32).cumsum(1); _memo[k], _memo[b.key, a.key, sep] = (m, c), (m.T, c.T)
    return _memo[k]


def touch(c, a, b, t, h):
    """Is any of samples a..b of one route close to any of samples t..h of the other? c counts the close pairs before each corner, so four numbers answer it."""
    a, b, t, h = a//S, b//S+1, t//S, h//S+1; return c[b, h]-c[a, h]-c[b, t]+c[a, t] > 0


@functools.lru_cache(400)
def passages(key, gates):
    """For every gate on a route: how many samples before each one lie inside it. Two numbers then tell whether a stretch enters the gate."""
    return {g: np.r_[0, np.cumsum([x == g for x in gates])] for g in sorted(set(gates)-{''})}


class Traffic:
    def __init__(self, routes, sep):
        self.r = dict(routes); self.sep = sep; self.tail = {k: 0 for k in routes}; self.auth = dict(self.tail); self.near, self.sum, self.gate = {}, {}, {}; self.broken, self.gone, self.wide, self.pair, self.trailer = set(), set(), set(), set(), {}
        for k in routes:
            self._put(k, routes[k], 0, 0)

    def _put(self, k, route, tail, auth):
        self.r[k], self.tail[k], self.auth[k], self.gate[k] = route, tail, auth, passages(route.key, tuple(route.gates))
        for j in self.r:
            if j != k:
                sep = self.sep+WIDER*(k in self.wide or j in self.wide); (self.near[k, j], self.sum[k, j]), (self.near[j, k], self.sum[j, k]) = near(route, self.r[j], sep), near(self.r[j], route, sep)
        if len(self.near) == len(self.r)*(len(self.r)-1):
            self.refuge = {k: not any(self.near[k, j][r.station//S].any() for j in self.r if j != k) for k, r in self.r.items()}

    def set(self, k, route):
        """Give robot k, standing in its own bay, another route. Refused (False) if somebody could then not finish any more."""
        old, before = (self.r[k], self.tail[k], self.auth[k]), set(self.stuck()); self._put(k, route, 0, 0)
        if set(self.stuck())-before:
            self._put(k, *old); return False
        return True

    def swap(self, k, route):
        """Exchange the rest of robot k's route. Both routes are the same up to the end of its reserved floor. Refused (False) if somebody else could then not finish any more, or if it could finish before and now cannot."""
        old, before = (self.r[k], self.tail[k], self.auth[k]), set(self.stuck()); assert np.array_equal(old[0].xy[:old[2]+1], route.xy[:old[2]+1]); self._put(k, route, *old[1:])
        if set(self.stuck())-before:
            self._put(k, *old); return False
        return True

    def shorten(self, k, h):
        """Robot k has promised to stop at sample h, before the end of its reserved floor. Giving floor back never blocks anybody, but it may leave k itself without a safe turn; that shows in stuck()."""
        self.auth[k] = min(self.auth[k], max(h, self.tail[k]))

    def free_exit(self, k, route):
        """Could robot k, standing in its bay, set off on this route right now? Only the first piece is looked at, so this is quick."""
        h = next(x for x in route.holds if x > 0); mine, gates = route.xy[:h+1:S], set(route.gates[:h+1])-{''}
        for j, (t, a) in self.held().items():
            r = self.r[j]
            if j != k and (cdist(mine, r.xy[t:a+1:S]).min() < self.sep or gates & set(r.gates[t:a+1])):
                return j
        return None

    def blocker(self, k, a, b, held):
        """Which robot's held floor stops robot k from owning samples a..b?"""
        want = [g for g, c in self.gate[k].items() if c[b+1] > c[a]]
        for j, (t, h) in held.items():
            if j != k and frozenset((j, k)) not in self.pair and (touch(self.sum[k, j], a, b, t, h) or any(self.gate[j][g][h+1] > self.gate[j][g][t] for g in want if g in self.gate[j])):
                return j

    def where(self, k, who):
        """Name of the floor robot k waits for: the gate both want, else the first place on its next piece that `who` holds."""
        r, a = self.r[k], self.auth[k]; b = next((h for h in r.holds if h > a), r.last); t, h = self.tail[who], self.auth[who]
        gate = set(r.gates[a:b+1]) & set(self.r[who].gates[t:h+1])-{''}; hit = np.flatnonzero(self.near[k, who][a//S:b//S+1, t//S:h//S+1].any(1))
        return gate.pop() if gate else place(*r.xy[(a//S+hit[0])*S]) if len(hit) else 'a safe order'      # last case: the floor is free, but going now could block others for good

    def held(self):
        return {k: (self.tail[k], self.auth[k]) for k in self.r if k not in self.gone}

    def stuck(self):
        """Robots that could not finish any more if the others only moved when it is their turn. Empty = safe.
        A move goes to a refuge: the own bay, or a station pad that no other route touches. Such moves only ever free floor, so their order does not matter."""
        held, todo = self.held(), {}
        for k, r in self.r.items():
            if k in self.broken or k in self.gone:                      # does not move by itself; its floor stays taken, or it has none because it is being towed
                continue
            stops = [r.station]*self.refuge[k]+[r.last]
            if self.auth[k] in stops:
                held[k] = (self.auth[k],)*2                             # its floor is already reserved up to there
            todo[k] = [s for s in stops if s > self.auth[k]]
        self._play(held, todo)
        for k in [k for k in todo if todo[k] and k in self.wide]:
            self._tow(k, held, todo)
        return [k for k, s in todo.items() if s]

    def _play(self, held, todo):
        moved = True
        while moved:
            moved = False
            for k, s in todo.items():
                if s and not self.blocker(k, held[k][1], s[0], held):
                    held[k] = (s.pop(0),)*2; moved = True

    def _tow(self, k, held, todo):
        """Robot k fetches a wreck and does not get through in one go, because somebody stands in the way who himself only waits for the wreck to go. It may stop at any hold line on its way with the wreck on its drawbar, which frees the floor of the wreck; do the others get on then?
        Whatever is found here is an order in which everybody moves one at a time, so the promise of stuck() stays the same. Changes held and todo only if robot k gets home that way; then nobody is worse off."""
        r = self.r[k]; at = {what: s for s, what in r.stops}; wrecks = [j for j in self.broken if frozenset((j, k)) in self.pair]; now, rest = dict(held), {j: list(s) for j, s in todo.items()}
        home = {j for j in todo if self.auth[j] > self.r[j].station or not self.r[j].stops}      # nothing left to do but to get home. Whoever still has work ahead may stand there for minutes, waiting for a helper who cannot get past the tow: nobody to count on
        while 'hitch' in at and rest[k]:
            for h in [h for h in r.holds if now[k][1] <= h and at['hitch'] < h <= at['drop']]:      # the end of the floor it already has counts too: nothing can keep it from getting there
                if self.blocker(k, now[k][1], h, now):
                    return
                there, left = {j: x for j, x in now.items() if j not in wrecks}, {j: list(s) for j, s in rest.items()}; there[k] = max(0, h-BACK-TRAIL), h; left[k] = [s for s in left[k] if s > h]; self._play(there, {j: s for j, s in left.items() if j == k or j in home})
                if sum(map(len, left.values())) < sum(map(len, rest.values())) and any(len(left[j]) < len(rest[j]) for j in rest if j != k) or not left[k]:
                    break
            else:
                return
            now, rest = there, left
        if 'hitch' in at:
            self._play(now, rest); held.update(now); todo.update(rest)

    def advance(self, k, i, may_go=True):
        """Robot k is at sample i. Release what lies behind it; near the end of its reservation, reserve up to the next hold line.
        Returns the robot it has to wait for, or None."""
        self.tail[k] = max(self.tail[k], i-BACK-self.trailer.get(k, 0)); r = self.r[k]
        if not may_go or self.auth[k] == r.last or self.auth[k]-i > ASK:
            return None
        old = self.auth[k]; to = next(h for h in r.holds if h > old); who = self.blocker(k, old, to, self.held())
        if not who:
            before = self.stuck(); self.auth[k] = to; bad = [b for b in self.stuck() if b not in before]      # with a broken robot, or one just let go in the repair bay, in the way some cannot finish anyway; nobody else may join them, but they do not hold up everybody
            if bad:
                self.auth[k] = old; who = next((b for b in bad if b != k), k)
        return who


def rehearse(missions, sep, rng=None, dwell=5.0, dt=0.25, log=None):
    """Point robots follow their paths under the rule. rng None = nominal speeds. Returns (finish times, closest pair distance)."""
    say = log.append if log is not None else (lambda e: None); routes = {k: Route(m["bay"], m["station"]) for k, m in missions.items()}; tr = Traffic(routes, sep); u = rng.uniform if rng else (lambda a, b: (a+b)/2)
    st = {k: {'i': 0.0, 'sec': 0, 'busy': m.get('start', 0)+(rng.uniform(0, 30) if rng else 0), 'left': False} for k, m in missions.items()}; done, t, closest, wait = {}, 0.0, 9.0, {}
    while len(done) < len(routes):
        t += dt
        if t > 900:
            return None, closest
        for k in sorted(routes, key=lambda k: wait.get(k, t)):
            s, r = st[k], routes[k]
            if k in done or t < s['busy']:
                continue
            who = tr.advance(k, int(s['i']), tr.auth[k] != r.station or s['left']); a, b, back = r.sec[s['sec']]; end = min(b, tr.auth[k])
            if who and s['i'] >= end and k not in wait:
                wait[k] = t; say((t, k, 'waits for', who, tuple(r.xy[int(s['i'])].round(1))))
            if s['i'] < end:
                if k in wait and not who:
                    say((t, k, 'resumes after', round(t-wait[k], 1), tuple(r.xy[int(s['i'])].round(1)))); del wait[k]
                s['i'] = min(end, s['i']+(0.2 if back else u(.35, .65))*dt/STEP)
                if rng and rng.random() < .01:
                    s['busy'] = t+rng.uniform(1, 8)                                                      # hesitates
            if s['i'] == b:
                if s['sec'] == 3:
                    done[k] = t; say((t, k, 'home', '', '')); continue
                if s['sec'] == 1 and not s['left']:
                    s['left'] = True; s['busy'] = t+dwell; say((t, k, 'at', r.station_id, '')); continue
                if tr.auth[k] > b:
                    s['sec'] += 1; s['i'] = float(r.sec[s['sec']][0]); s['busy'] = t+(u(3, 6) if back else 0)      # turn on the spot after reversing
        q = np.array([routes[k].xy[int(st[k]['i'])] for k in routes])
        if len(q) > 1:
            m = cdist(q, q); closest = min(closest, float(m[np.triu_indices(len(q), 1)].min()))
        g = [n for n in (routes[k].gates[int(st[k]['i'])] for k in routes) if n]; assert len(g) == len(set(g)), 'two robots in one gate'
    return done, closest


if __name__ == '__main__':
    import random
    from multiprocessing import Pool
    import yaml
    from routes import D, ROOT
    cfg = yaml.safe_load(open(ROOT+'/config/fleet.yaml')); sep = cfg['traffic']['separation_m']; bays = [c['id'] for c in D['chargers']]; ids = [s['id'] for s in D['stations']]

    def one(seed):
        """Even seeds: the demo missions with random timing. Odd seeds: eight random stations as well."""
        rng = random.Random(seed); m = {k: dict(v) for k, v in cfg['robots'].items()}
        if seed % 2:
            for k, s in zip(m, rng.sample(ids, len(m))):
                m[k]['station'] = s
        return seed, rehearse(m, sep, rng, cfg['traffic']['dwell_s'])
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 120
    with Pool(8) as p:
        res = p.map(one, range(n), chunksize=1)
    bad = [s for s, (d, c) in res if d is None]; low = min(c for _, (_, c) in res)
    print(f'{n} randomised eight-robot rehearsals: {len(bad)} deadlocks {bad or ""}, closest two path positions {low:.2f} m (rule: {sep} m), never two robots in one gate')
    assert not bad and low > sep-.12
