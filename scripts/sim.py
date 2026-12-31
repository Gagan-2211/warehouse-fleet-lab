#!/usr/bin/env python3
"""The same Hub and Agent code as in the Gazebo runs, with POINT ROBOTS instead of a physics simulation: each robot slides along its route at the planned speed, with random hesitation.
Messages travel as JSON with random delays, can get lost and can arrive twice (log entries for the hub excepted). Coupling, towing and repair are only followed as positions here; their physics is tested in Gazebo.
A docking by camera is only a time and an outcome here (Point.dock): nothing in this file shows that a camera finds a tote.
A load is only a name that changes its place here (payload.PointRig): this tests the order of the steps, the books and the messages, and says nothing about weight, friction or whether a fork can lift it.
Good for hundreds of task streams; says nothing about steering, localisation, forces or contacts.
usage: sim.py --check [N] [FIRST]   N random streams with lost and doubled messages, dead agents, drive faults, broken tiles, joint jobs, wrong service times, power drains, cancellations and closed roads: no rule may be broken, nobody may collide, drive below the reserve or hang
       sim.py --scenario NAME [--policy cost|nearest] [--seed N] [--all]    one scenario of config/scenarios.yaml, prints what happens"""
import collections
import heapq
import json
import math
import os
import random
import sys

import numpy as np
from scipy.spatial.distance import cdist

from audit import audit
from load import injected
from market import B, CFG, HUB, P_IDLE, RULE, Agent, Hub, task
from payload import FORK, PAY, PLACES, PointRig, aroused
from peers import apart
from routes import AXLES, D, G, LANES, STEP, Parked

STATIONS = [s['id'] for s in D['stations']]; ROBOTS = sorted(CFG['robots'])


class Point:
    """Stands in for the robot below its agent: follows the reserved path and reports the end of each drive."""

    def __init__(self, rng, bay):
        r = Parked(bay); self.rng, self.x, self.m, self.end, self.stopped, self.rest = rng, 0.0, None, 0, False, 0.0; self.pace = 1.0; self.at = (*map(float, r.xy[0]), float(r.yaw[0])); self.tower = None; self.free = False; self.towed_from = None; self.back = 0.0
        self.eyes, self.totes, self.blind, self.docks, self.job, self.answer = None, {}, [], 0, None, None      # docking: own random numbers, so that runs without it stay what they were; station -> place of the tote or None; as dock_blind in config/scenarios.yaml; dockings so far; the one under way; its end

    def drive(self, m, end):
        if m is not self.m:
            self.m, self.x = m, float(m.i)
        self.x = max(self.x, m.i); self.end = end; self.pace = self.rng.uniform(.88, 1.06); self.stopped = False
        if m.sec == m.r.dock:
            self.docks += 1; self.job = {}

    def brake(self):
        self.stopped = True

    def place(self):
        """(x, y, yaw)"""
        if self.tower:
            r, x = self.tower.m.r, int(self.tower.x); w = float(r.yaw[x]); h = float(r.xy[x][0])-AXLES/2*math.cos(w), float(r.xy[x][1])-AXLES/2*math.sin(w); w = math.atan2(h[1]-self.at[1], h[0]-self.at[0]); self.at = h[0]-AXLES/2*math.cos(w), h[1]-AXLES/2*math.sin(w), math.remainder(w+self.back, 2*math.pi)      # a trailer: the drawbar's end pulls it, its wheels only roll forwards
        elif self.m:
            i = int(self.x); self.at = (*map(float, self.m.r.xy[i]), float(self.m.r.yaw[i]))
        return self.at

    def dock(self, t, dt):
        """One tick of a docking: 15 to 30 s to the pad. Without a tote it gives up after 45 s where it stands. A gap in the pictures costs its own length; one of more than 15 s, the supervisor's own patience, ends the docking 45 s after it began, part-way. Times rounded from the supervisor's limits and the lab's runs. Returns joules used."""
        j, m = self.job, self.m; a, b, _ = m.r.sec[m.sec]; was = self.x
        if not j:
            s = self.eyes.uniform(15, 30); at, gap = self.blind[self.docks-1] if self.docks <= len(self.blind) else (0, 0); j.update(t0=t-dt, x0=self.x, s=s, ok=True, end=s+gap, why='docked', back=int(gap > 1))
            if not self.totes.get(m.station):
                j.update(s=1e9, ok=False, end=45.0, why='target not found')
            elif gap > 15:
                j.update(ok=False, end=at+45.0, why='target lost', lost=at)
        on = t-j['t0']
        if self.stopped or on >= j['end']:
            self.answer = {'ok': j['ok'] and not self.stopped, 'why': 'stopped by the fleet' if self.stopped else j['why'], 'seconds': round(on, 1), 'recoveries': j['back']}; self.job = None; self.x = float(b) if self.answer['ok'] else self.x; self.stopped = not self.answer['ok']      # stands there until the next order
        else:
            self.x = max(self.x, j['x0']+(b-j['x0'])*min(1.0, min(on, j.get('lost', on))/j['s']))
        k = np.arange(a, b+1); work = lambda x: float(np.interp(x, k, m.r.e[a:b+1])-P_IDLE*np.interp(x, k, m.r.t[a:b+1])); return P_IDLE*dt+max(0.0, work(self.x)-work(was))

    def step(self, t, dt):
        """Moves on; returns joules used."""
        m = self.m
        if self.job is not None and not self.tower:
            return self.dock(t, dt)
        if m is None or self.stopped or self.tower or t < self.rest or self.x >= self.end:
            return P_IDLE*dt
        if self.rng.random() < .002:
            self.rest = t+self.rng.uniform(1, 6)
        a, b, _ = next(s for s in m.r.sec if s[0] <= self.x <= s[1]); k = np.arange(a, b+1); was = self.x; self.x = min(float(self.end), float(np.interp(np.interp(self.x, k, m.r.t[a:b+1])+dt*self.pace, m.r.t[a:b+1], k)))
        return float(np.interp(self.x, k, m.r.e[a:b+1])-np.interp(was, k, m.r.e[a:b+1]))


def play(tasks, pct, policy='cost', closed=(), seed=0, loss=0.0, double=0.0, late=None, dead=None, stuck=None, drain=None, no_meter=None, site=None, clear=(), snap=None, stale=0.0, limit=3600, dt=.1, study=None, noise=0.0, dock=None, blind=None, loads=None, fork_faults=None, rise=None):
    """One whole run. rise {robot: trouble as in payload.aroused}; late {robot: s} delays its bids; dead {robot: s} ends its agent; stuck {robot: s} nails it to the floor; drain {robot: one or several of {from_s, until_s, W, driving_only}} empties its battery faster; no_meter {robot: one or several of {from_s, until_s}}: its power meter does not answer; site: see market.Agent; snap: the drawbar opens after so many metres; noise: standard deviation of the power meter's readings in watts; dock {docking station: place of the tote, or None if there is none}; blind {robot: [[from_s, for_s], ..]} no pictures in its first, second .. docking; loads, fork_faults: as scenarios.loads() gives them; stale: share of messages of every kind that arrive a second time 5 to 60 s later.
    Returns events, broken promises and the facts of the run."""
    rng = random.Random(seed); post, ev, wrong, count, then, soon = [], [], [], [0], {}, []; hiss = random.Random(f'{seed} noise'); names = sorted(pct); t = 0.0; site = {**(site or {}), 'study': study is not None}

    def mail(to, m, slow=0.0):
        way = to, m.get('robot') if to == 'hub' else m.get('from'); sure = m['type'] in ('event', 'disabled', 'reentry', 'failed', 'hazard')      # what the log and the books live on goes over a line that repeats until it is through
        for _ in range(1 if sure else (rng.random() >= loss)+(rng.random() < double)):
            count[0] += 1; at = t+rng.uniform(.003, .06)+slow
            if not slow:                                                         # like the real transport, one sender's messages do not overtake each other
                at = then[way] = max(at, then.get(way, 0))
            heapq.heappush(post, (at, count[0], to, json.dumps(m)))
        if stale and rng.random() < stale:
            count[0] += 1; heapq.heappush(post, (t+rng.uniform(5, 60), count[0], to, json.dumps(m)))
    say = lambda event, robot='', **kw: ev.append({'t': round(t, 3), 'event': event, 'robot': robot, **json.loads(json.dumps(kw))}); body = {k: Point(random.Random(f'{seed}{k}'), CFG['robots'][k]['bay']) for k in names}
    for k in names:
        body[k].eyes, body[k].totes, body[k].blind = random.Random(f'{seed}{k} dock'), dock or {}, (blind or {}).get(k, [])

    def hitch(k, cmd):
        me = body[k]
        if cmd == 'release':
            v = next((b for b in body.values() if b.tower is me), None)
            if v:
                v.place(); v.tower = v.m = None; soon.append((t+.2, k, {'state': 'open', 'why': 'released', 'force_N': 0, 'distance_m': AXLES}))
            return
        v = body[cmd.split()[1]]; a, b = me.place(), v.place(); far = math.dist(a[:2], b[:2]); pin = a[0]-AXLES/2*math.cos(a[2]), a[1]-AXLES/2*math.sin(a[2]); ends = [math.dist(pin, (b[0]+s*AXLES/2*math.cos(b[2]), b[1]+s*AXLES/2*math.sin(b[2]))) for s in (1, -1)]; back = math.pi*(ends[1] < ends[0]); ok = v.free and min(ends) < .08 and abs(math.remainder(a[2]-b[2]-back, 2*math.pi)) < .873;  soon.append((t+.3, k, {'state': 'coupled' if ok else 'refused', 'why': f'hitch points {min(ends):.2f} m apart at its {"back" if back else "front"}, wheels {"free" if v.free else "locked"}', 'force_N': 0, 'distance_m': round(far, 3)}))
        if ok:
            v.tower = me; v.back = back; me.towed_from = me.x
    rig = {k: PointRig(k, loads, (fork_faults or {}).get(k)) for k in PAY['robots'] if loads and k in names}; assert len(rig) < 2      # shortcut: each rig keeps its own copy of the loads; share one if a second robot gets a fork
    hub = Hub(names, tasks, policy, lambda m: [mail(k, m) for k in names], say, closed, clear, {x: v['at'] for x, v in (loads or {}).items() if not v.get('unknown')}); peers = collections.Counter()

    def drive(k, m, end):
        # Observe the actual start command, rather than send a diagnostic packet
        # on the simulated transport. Logging must not alter protocol timing/RNG.
        if m.sec == m.r.dock:
            say('DOCK STARTED', k, task=m.task, version=m.version, station=m.station, attempt=m.docks+1)
        body[k].drive(m, end)

    bot = {k: Agent(k, pct[k], lambda m, k=k: mail('hub', {**m, 'robot': k}, (late or {}).get(k, 0) if m['type'] == 'bid' else 0), lambda m,end,k=k:drive(k,m,end), body[k].brake, lambda m: mail(m['to'], m), lambda c, k=k: hitch(k, c), lambda on, k=k: setattr(body[k], 'free', on), lambda how, m: peers.update([how]), names, site, (lambda slide, lift=0.0, k=k: slide is None or rig[k].order(slide, lift, t)) if k in rig else None) for k in names}
    isolated_requests = {}; point_stops = {}
    def request_isolation(req):isolated_requests[req['robot']]=req
    def observe_isolation(req,now):
        k=req['robot'];st=point_stops.get(k);body_k=body[k]
        if not st or not body_k.stopped or body_k.free or body_k.tower or now-req['requested']<.2 or abs(body_k.x-st['x'])>1e-8:return None
        x,y,yaw=body_k.place();return (dict(robot=k,stamp=now,last_lease=st['stamp'],request_stamp=req['last_stamp'],stationary_s=now-st['time'],wheel_speed_mps=0.,target_speed_mps=0.,latched=True,matched=abs(st['stamp']-req['last_stamp'])<=.03,neutral=False,stopped=True),dict(pose_stamp=now,cov_stamp=now,odom_stamp=now,still_s=now-st['time'],linear_max=0.,angular_max=0.,odom_travel_m=0.,odom_turn_rad=0.,uncertainty_m=0.,x=x,y=y,yaw=yaw,source='point synthetic localisation only'))
    hub.isolation_request=request_isolation;hub.isolation_observe=observe_isolation
    hub.start(0.0); say('READY', robots=len(names)); drove = {k: 0.0 for k in names}; low = {k: 0.0 for k in names}; closest = 9.0; tiles = 9.0; coupled = []; lowest = {k: 100.0 for k in names}; rolled = {k: 0.0 for k in names}
    while not hub.finished() and t < limit:
        t = round(t+dt, 3)
        for k, z in (rise or {}).items():
            aroused(z, bot[k], t); dead = {**(dead or {}), k: z.pop('dies_at_s')} if 'dies_at_s' in z else dead; drain = {**(drain or {}), k: z.pop('drain')} if 'drain' in z else drain
        for k in names:
            alive = t < (dead or {}).get(k, 1e9); p, b = body[k], bot[k]; was = p.x
            if not alive and t >= (dead or {}).get(k, 1e9)+.65 and not p.tower and not p.free:
                p.brake()
                if k not in point_stops:point_stops[k]=dict(time=t,x=p.x,stamp=b.t)

            if t < (stuck or {}).get(k, 1e9):
                J = p.step(t, dt); J = P_IDLE*dt+(J-P_IDLE*dt)*b.weight+PAY['draw_W']*dt*bool(b.m and b.m.hand) if k in rig else J; extra, meter = injected({'drain': (drain or {}).get(k), 'no_meter': (no_meter or {}).get(k)}, t, p.x != was)
                b.burn(J, J+extra*dt, dt, p.x != was, meter, hiss.gauss(0, noise) if noise else 0.0) if alive else None
            go = (p.x-was)*STEP; drove[k] += go; low[k] += go*(b.real_pct < B['reserve_pct']); lowest[k] = min(lowest[k], b.real_pct)
            if b.real_pct <= 0 and go > 1e-9:
                wrong.append(f'{t}: {k} moved with an empty battery')
            rolled[k] = rolled[k]+go if alive and b.state in ('FAULT', 'DISABLED') and not p.tower else 0.0
            if rolled[k] > .6 >= rolled[k]-go:                                   # more than it needs to come to rest
                wrong.append(f'{t}: {k} drives although it is {b.state}')
            if snap and p.towed_from is not None and (p.x-p.towed_from)*STEP > snap and any(v.tower is p for v in body.values()):
                v = next(v for v in body.values() if v.tower is p); v.place(); v.tower = v.m = None; p.towed_from = snap = None; soon.append((t, k, {'state': 'broken', 'why': 'made to break', 'force_N': 999, 'distance_m': AXLES}))
            b.pose = p.place()
            if k in rig:
                g = rig[k]; g.step(t, dt, next((x for x in PLACES if math.dist(b.pose[:2], G[x]['work'][:2]) < .1), None)); b.feel(g.fork(t), t) if alive else None
                for x in PLACES:
                    s = g.rails(x, t); b.feel_rails(x, s, t) if alive else None; hub.see(x, s['left'], s['right'], t)
                if go > 1e-9 and g.slide > FORK['stowed_m']:
                    wrong.append(f'{t}: {k} drives with its fork {g.slide:.2f} m out')
            if not alive and p.job is not None:                                  # its program is dead: no more scans for the supervisor, which stops (docking.py)
                p.stopped = True
            if p.answer:
                h, p.answer = p.answer, None; b.on_dock(h, t) if alive else None
            if alive and p.m is not None and p.m is b.m and b.m.busy and p.job is None:      # while it docks, its number stays where the docking began, as in agent.py
                b.m.i = max(b.m.i, int(p.x))
                if p.x >= b.m.end and b.m.result is None:
                    b.m.result = True
        while post and post[0][0] <= t:
            _, _, to, m = heapq.heappop(post); m = json.loads(m)
            if to == 'hub':
                hub.hear(m, t)
            elif t < (dead or {}).get(to, 1e9):
                (bot[to].listen if m['type'] == 'peer' else bot[to].hear)(m, t)
        for x in [x for x in soon if x[0] <= t]:
            soon.remove(x); bot[x[1]].on_hitch(x[2], t)
        for k in names:
            if t < (dead or {}).get(k, 1e9):
                bot[k].tick(t); mail('hub', {**bot[k].report_state(), 'robot': k})
        hub.tick(t); at = {k: body[k].place() for k in names}; q = np.array([at[k][:2] for k in names]); far = cdist(q, q); near = [(far[i, j], names[i], names[j]) for i in range(len(names)) for j in range(i)]
        for f, a, b in near:
            if frozenset((a, b)) in hub.floor.pair or a in hub.floor.gone or b in hub.floor.gone:
                coupled.append(f)
            elif f < closest:
                closest = float(f)
        for z in site.get('tiles', []):
            if z['from_s'] <= t < z.get('until_s', 1e9):
                tiles = min(tiles, min(float(apart(q[i], z['box'])) for i in range(len(names))))
        out = [k for k in names if body[k].m is not None and not body[k].tower and body[k].m is bot[k].m]; g = [(body[k].m.r.gates[int(body[k].x)], k) for k in out]
        for i, (a, k) in enumerate(g):
            for b, j in g[:i]:
                if a and a == b and frozenset((j, k)) not in hub.floor.pair:
                    wrong.append(f'{t}: {j} and {k} in one gate')
        if len(wrong) > 20:
            break
    hub.finished() or hub.deadline(t); say('END', result='FAULT' if hub.halted else 'ALL HOME' if hub.finished() else 'TIME LIMIT'); bad, sums = audit(ev, names); wrong += bad
    if t >= limit:
        wrong.append('not finished: '+str({k: (b['state'], b['task'], b['i'], bot[k].state) for k, b in hub.bots.items()})+str({q['id']: q['state'] for q in hub.tasks.values() if q['state'] not in ('DONE', 'FAILED', 'CANCELLED')}))
    if closest < RULE['separation_m']-.12:
        wrong.append(f'two robots {closest:.2f} m apart')
    if coupled and min(coupled) < AXLES-.08:                                      # bodies at least 5 cm apart in the tightest bend
        wrong.append(f'tower and towed robot {min(coupled):.2f} m apart')
    if tiles < CFG['traffic'].get('keep_m', .45):
        wrong.append(f'a robot {tiles:.2f} m from a broken tile')
    for k in names:
        if low[k] > .05:
            wrong.append(f'{k} drove {low[k]:.2f} m below the reserve')
    for x, p in hub.book.at.items():                                             # the books against where the loads really are
        if rig and p in PLACES and not loads[x].get('missing') and next(iter(rig.values())).at[x] != p:
            wrong.append(f'{x} is at {next(iter(rig.values())).at[x]}, the books have it at {p}')
    if study is not None:
        study += [(k, bot[k].law, n, i, x, w) for k in names for n, rows in bot[k].fits.items() for i, (x, w) in enumerate(rows)]
    done = [e for e in ev if e['event'] == 'DONE' and e['station'] != 'REPAIR' and '+H' not in e['task']]; took = {q['id'] for q in tasks}; home = [e for e in ev if e['event'] == 'HOME']
    return ev, wrong, {**sums, 'done': len(done), 'late_tasks': sum(e['late'] for e in done), 'failed': sum(e['event'] == 'FAILED' and e['task'] in took for e in ev), 'cancelled': sum(e['event'] == 'CANCELLED' and e['task'] in took for e in ev), 'mean_took_s': round(float(np.mean([e['took_s'] for e in done])), 1) if done else None,
                       'end_s': t, 'driven_m': round(sum(drove.values()), 1), 'closest_m': round(closest, 2), 'tile_m': round(tiles, 2), 'waited_s': round(sum(e['waited_s'] for e in ev if e['event'] == 'GO'), 1), 'trips': len(home), 'under_reserve': sum(e.get('real_pct', e['pct']) < B['reserve_pct'] for e in home), 'low_m': round(sum(low.values()), 2), 'lowest_pct': round(min(lowest.values()), 1),
                       'repaired': sum(e['event'] == 'HEALTHY' for e in ev), 'reroutes': sum(e['event'] == 'REROUTE' for e in ev), 'messages': dict(peers), 'battery_end': {k: round(b.real_pct) for k, b in bot.items()}}


def stream(rng, n, gap, **kw):
    """n random tasks, on average `gap` seconds apart."""
    t, out = 2.0, []
    for i in range(n):
        s = rng.choice(STATIONS); out.append(task(f'T{i+1:02}', s, round(t, 1), rng.choice((1, 1, 2, 3)), round(t+rng.uniform(120, 400), 1) if rng.random() < .4 else None, **kw)); t += rng.expovariate(1/gap)
    return out


def tile(rng, from_s=0.0, until_s=None, lane=None, n=1):
    """A broken tile, 0.4 m wide, on the middle of a random lane."""
    a, b = LANES[lane or rng.choice(sorted(LANES))]; f = rng.uniform(.3, .7); x, y = a[0]+f*(b[0]-a[0]), a[1]+f*(b[1]-a[1]); return {'id': f'TILE-{n}', 'box': [round(v, 2) for v in (x-.2, y-.2, x+.2, y+.2)], 'from_s': from_s, **({'until_s': until_s} if until_s else {})}


def drive_fault(rng, after=0.0, lane=None, n=1):
    """A drive fault for the first robot that passes a random place on a random lane after a given time."""
    ln = lane or rng.choice(sorted(LANES)); a, b = LANES[ln]; f = rng.uniform(.2, .8); return {'id': f'FAULT-{n}', 'lane': ln, 'at': [round(a[0]+f*(b[0]-a[0]), 2), round(a[1]+f*(b[1]-a[1]), 2)], 'yaw': math.atan2(b[1]-a[1], b[0]-a[0]), 'after_s': after}


PAIRS = [('RCV-1', 'RCV-2'), ('RCV-2', 'RCV-1'), ('RCV-3', 'RCV-4'), ('TRN-1', 'TRN-2'), ('TRN-2', 'TRN-1'), ('QA-1', 'QA-2'), ('QA-2', 'QA-1'), ('PNP-1', 'PNP-2')]; KINDS = ('plain', 'late bids', 'an agent dies', 'a robot gets stuck', 'closed roads', 'longer work', 'power drain', 'joint jobs', 'broken tiles', 'drive faults', 'everything')


def rough(seed):
    """A random stream with random trouble."""
    rng = random.Random(seed); names = rng.sample(ROBOTS, rng.choice((4, 6, 8, 8, 8))); jobs = stream(rng, rng.randint(3, 14), rng.choice((3, 10, 30))); pct = {k: rng.uniform(25, 100) for k in names}; what = KINDS[seed % len(KINDS)] if seed < 1000 else 'battery faults'; al = what == 'everything'; site, clear = {'work': {}, 'tiles': [], 'fault': []}, []
    if rng.random() < .4:
        for q in rng.sample(jobs, 2):
            q['cancel'] = round(q['at']+rng.uniform(0, 120), 1)
    if what == 'longer work' or al:
        site['work'] = {q['id']: round(rng.uniform(20, 160), 1) for q in rng.sample(jobs, 2)}
    if what == 'joint jobs' or al:
        for q in rng.sample(jobs, 2):
            a, b = rng.choice(PAIRS); q.update(station=a, pair=b, needs='lift', joint_s=round(rng.uniform(5, 15), 1), service_s=8.0)
    if what == 'broken tiles' or al:
        for i in range(rng.choice((1, 1, 2))):
            until = rng.choice((None, rng.uniform(150, 400))); site['tiles'].append(tile(rng, 0.0, until, n=i+1)); clear += [{'id': f'TILE-{i+1}', 'at': round(until+1, 1)}] if until else []
    if what == 'drive faults' or al:
        site['fault'] = [drive_fault(rng, rng.uniform(5, 150), n=i+1) for i in range(rng.choice((1, 2, 3)))]
    kw = {'loss': rng.choice((0, .01, .05)), 'double': rng.choice((0, .05)), 'stale': rng.choice((0, 0, .02)), 'late': {k: rng.uniform(.5, 6) for k in rng.sample(names, 1)} if what == 'late bids' else None, 'dead': {rng.choice(names): rng.uniform(3, 200)} if what == 'an agent dies' else None, 'stuck': {rng.choice(names): rng.uniform(5, 200)} if what == 'a robot gets stuck' else None,
          'closed': tuple(rng.sample(['A1N', 'A2S', 'A3N', 'A4S', 'X2', 'N3', 'E1', 'S3'], 2)) if what == 'closed roads' else (), 'drain': {k: {'from_s': rng.uniform(5, 60), 'W': rng.uniform(50, 250)} for k in rng.sample(names, 2)} if what == 'power drain' or al else None, 'snap': rng.uniform(1, 8) if what == 'drive faults' and rng.random() < .2 else None}
    if what == 'battery faults':                                                 # from seed 1000 on, so that the earlier seeds still give the same streams: loads that pass, stay, come back or only show while driving, and robots without readings, some of them with a load that had already been measured
        kw['drain'] = {k: rng.choice((lambda a, W: {'from_s': a, 'until_s': a+rng.uniform(10, 250), 'W': W}, lambda a, W: {'from_s': a, 'W': W}, lambda a, W: [{'from_s': a+n*rng.uniform(120, 260), 'until_s': a+n*120+rng.uniform(20, 90), 'W': W} for n in range(3)], lambda a, W: {'from_s': a, 'until_s': a+rng.uniform(60, 400), 'W': W, 'driving_only': True}))(rng.uniform(5, 200), rng.uniform(30, 220)) for k in rng.sample(names, 3)}
        meter_candidates = [k for k in names if not isinstance(kw['drain'].get(k), list)]
        # Keep the original generator and RNG sequence whenever two eligible robots exist.
        # With four robots and three recurring loads, retain two missing-meter faults by
        # supplementing the sole eligible robot with a recurring-load robot.
        meter_robots = rng.sample(meter_candidates, 2) if len(meter_candidates) >= 2 else meter_candidates + rng.sample([k for k in names if k not in meter_candidates], 2-len(meter_candidates))
        def meter_start(k):
            load = kw['drain'].get(k)
            if isinstance(load, list):
                return load[0]['from_s']+rng.uniform(4, 60)
            return load['from_s']+rng.uniform(4, 60) if isinstance(load, dict) else rng.uniform(5, 250)
        kw['no_meter'] = {k: {'from_s': a, 'until_s': a+rng.uniform(4, 250)} for k, a in ((k, meter_start(k)) for k in meter_robots)}
    try:
        ev, wrong, sums = play(jobs, pct, rng.choice(('cost', 'nearest')), seed=seed, site=site, clear=clear, limit=3000, **kw)
    except Exception:
        import traceback
        return seed, what, ['CRASH '+traceback.format_exc()[-900:]], None
    return seed, what, wrong, sums


def show(ev):
    for e in ev:
        if e['event'] not in ('BAY',):
            x = {k: v for k, v in e.items() if k not in ('t', 'event', 'robot', 'raw', 'key', 'old', 'parts')}; print(f"{e['t']:7.1f} {e['robot']:4}{e['event']:10}", *(f'{k}={v}' for k, v in x.items()))


if __name__ == '__main__':
    if sys.argv[1] == '--check':
        from multiprocessing import Pool
        n = int(sys.argv[2]) if len(sys.argv) > 2 else 88; first = int(sys.argv[3]) if len(sys.argv) > 3 else 0
        with Pool(int(os.environ.get('PROCS', 10))) as p:
            res = []
            for r in p.imap_unordered(rough, range(first, first+n)):
                res.append(r); len(res) % 40 or print(len(res), 'streams played', flush=True)
        bad = sorted(r for r in res if r[2]); lines = []; fine = [r for r in res if r[3]]
        for w in (*KINDS, 'battery faults'):
            r = [s for _, k, _, s in fine if k == w]; add = lambda key: sum(s[key] for s in r)
            if r:
                lines.append(f"{w:19} {len(r):4} streams: {add('done')} tasks done, {add('failed')} failed, {add('cancelled')} cancelled, {add('requeued')} back in the list; {add('handovers')} handovers, {add('helpers')} helpers, {add('disabled')} out of order, {add('recoveries')} fetched, {add('repaired')} repaired, {add('reroutes')} new routes; {add('trips')} trips home, {add('under_reserve')} below 20 %, lowest {min(s['lowest_home_pct'] or 100 for s in r)} %; closest two robots {min(s['closest_m'] for s in r)} m")
        for seed, k, wrong, _ in bad[:14]:
            lines.append('\n    '.join([f'seed {seed} ({k}):', *wrong[:4]]))
        lines.append(f'{n} random task streams (seeds {first} to {first+n-1}), {len(bad)} with a problem: {[r[0] for r in bad]}'); print(*lines, sep='\n'); out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'results/offline'); os.makedirs(out, exist_ok=True); open(out+'/check.txt', 'w').write('\n'.join(lines)+'\n')
        add = lambda key: sum(r[3][key] for r in fine); json.dump({'result': 'FAIL' if bad else 'PASS', 'streams': n, 'with_problem': len(bad), 'text': f"{n} streams with lost, late and doubled messages, dead agents, stuck robots, drive faults, broken tiles, joint jobs, longer work, power drains, closed roads and cancellations: {add('done')} tasks done, {add('failed')} given up, {add('cancelled')} cancelled, {add('handovers')} handovers, {add('helpers')} helpers, {add('recoveries')} recoveries, {add('trips')} trips home with {add('under_reserve')} below the reserve; {len(bad)} streams with a broken rule, a collision, driving below the reserve or an open task"}, open(out+'/check.json', 'w'), indent=1); sys.exit(bool(bad))
    import scenarios
    opt = lambda name, default: sys.argv[sys.argv.index(name)+1] if name in sys.argv else default
    c = scenarios.load(sys.argv[2]); of = lambda what: {k: v[what] for k, v in c['trouble'].items() if what in v}
    ev, wrong, sums = play(c['tasks'], c['battery'], opt('--policy', c['policy']), c['closed'], int(opt('--seed', 0)), late=of('late_bids_s'), dead=of('dies_at_s'), drain=of('drain'), no_meter=of('no_meter'), site=c.get('site'), clear=c.get('clear', ()), snap=c.get('snap'), dock=c.get('dock'), blind=of('dock_blind'), loads=c.get('loads'), fork_faults=c.get('fork_faults'), rise=scenarios.rise(c)); show(ev if '--all' in sys.argv else [e for e in ev if e['event'] not in ('BID', 'PASS')]); print(sums); print('problems:', wrong or 'none'); sys.exit(bool(wrong))
