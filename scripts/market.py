#!/usr/bin/env python3
"""The market for tasks, without ROS. Agent = what one robot decides for itself: may it bid, what would the job cost it, does its battery still get it home, when does it ask others for help.
Hub = announces tasks, keeps the books (who owns which task, in which version) and the reservations of floor and charging bays. It never sends a motor command.
agent.py and hub.py connect these two classes to the simulated robots (one process each); sim.py runs the same classes with point robots.
Two lines: hub <-> robots (dictionaries with a 'type'), and robot <-> robot (scripts/peers.py). Help is asked for, offered and agreed on the second line; the hub only makes the change of owner final."""
import json
import math

import numpy as np
import yaml

from load import Load
from metrics import MASS, P_IDLE
from outlook import inputs, waiting
from payload import AGAIN, CHECK, MODULE_KG, PAY, PLACES, Book, Handling, aside
from peers import Hazards, Mail, apart
from routes import D, DOCK, DOCKS, G, LANES, PAD, ROOT, STEP, Parked, keyed, lane_at, movement, pad_of, place, refusal, route
from isolation import certified_interval
from traffic import S, TRAIL, WIDER, Traffic, near

CFG = yaml.safe_load(open(ROOT+'/config/fleet.yaml')); HUB = yaml.safe_load(open(ROOT+'/config/hub.yaml')); A, C, B, RULE = HUB['auction'], HUB['cost'], HUB['battery'], CFG['traffic']; E, P, Q, HZ, TOW, REPAIR = (HUB[k] for k in ('energy', 'peers', 'queue', 'hazard', 'tow', 'repair'))
LOAD = HUB['load']; MEASURED = json.load(open(ROOT+'/config/measured.json'))['controllers']; KIND = {'RCV': 'receiving', 'STO': 'storage', 'TRN': 'transport', 'PNP': 'pick_and_place', 'QA': 'inspection', 'DSP': 'dispatch'}
SHELTER, STARVED = HUB['shelter'], HUB['starved']
FINAL = ('DONE', 'FAILED', 'CANCELLED'); SEP = RULE['separation_m']; BRAKING = round(.7/STEP)      # samples a robot needs to stop from full speed, with some room


def lane_gap(s):
    """Metres from the middle of a station's pad to the middle of the nearest lane."""
    w = np.array(G[s]['work'][:2], float); return min(float(np.hypot(*(a+np.clip((w-a)@(b-a)/((b-a)@(b-a)), 0, 1)*(b-a)-w))) for a, b in LANES.values())


OFF_LANE = [s['id'] for s in D['stations'] if lane_gap(s['id']) >= SHELTER['off_lane_m']]      # stations where a robot that stops for good is in nobody's way


def task(id, station, at, priority=1, due=None, service_s=None, cancel=None, pair=None, needs=None, joint_s=0.0, load=None, to=None):
    """One task. at, due, cancel: seconds after the fleet is ready. priority: higher goes first. pair, needs, joint_s: a second robot with this skill has to work at this other station at the same time, for this long.
    load, to (Phase 8): this load is taken at `station` and set down at `to`. Such a task is done when the load rests there, not when a robot has been there."""
    ids = {s['id'] for s in D['stations']}; assert station in ids | set(DOCKS) and (pair is None or pair in ids), station      # the second place of a joint job cannot be a docking station
    assert (load is None) == (to is None) and (load is None or station in PLACES and to in PLACES and station != to and not pair), (station, to)
    kind = KIND[station.split('-')[0]]; service_s = 2*PAY['plan_s'] if load else service_s; return {**({'load': load, 'to': to, 'from': station, 'phase': 'take'} if load else {}), 'id': id, 'station': station, 'kind': kind, 'at': at, 'priority': priority, 'due': due, 'service_s': service_s or HUB['service_s'][kind], 'cancel': cancel, 'pair': pair, 'needs': needs, 'joint_s': joint_s}


# ---------------------------------------------------------------- the price of a job

def points(q):
    """The cost of a job for one robot, part by part (config/hub.yaml). The audit recomputes every bid with this."""
    low = (B['comfort_pct']-q['after_pct'])/(B['comfort_pct']-B['reserve_pct'])
    return {'travel': C['travel']*q['travel_s']/60, 'completion': C['completion']*(q['service_s']+q['home_s'])/60, 'waiting': C['waiting']*q['waiting_s']/60, 'tracking': C['tracking']*q['error_m']/C['margin_m'],
            'energy': C['energy']*q['energy_kJ']/5, 'battery': C['battery']*min(1.0, max(0.0, low))}


# ---------------------------------------------------------------- one robot

class Mission:
    """One trip. kind: task, handover (what is left of somebody else's task), assist (second robot of a joint job), recovery (fetch a broken robot), reentry (home from the repair bay)."""

    def __init__(self, n, kind, m, r, t):
        self.n, self.kind, self.r, self.t = n, kind, r, t; self.task, self.version, self.station, self.service_s, self.other = m.get('task'), m.get('version'), m.get('station'), float(m.get('left_s') or 0), m.get('other')
        self.full = None; self.joint_s, self.pair, self.needs = float(m.get('joint_s') or 0), m.get('pair'), m.get('needs'); self.known = m.get('known', True); self.rev = self.i = self.sec = self.done = self.tries = self.auth = self.docks = 0; self.served = self.off = 0.0
        self.lacks = None; self.busy = self.cancelled = self.frozen = self.ready = self.towing = False; self.finished = kind == 'reentry'; self.end = self.result = self.wait = self.who = self.where = self.cap = self.at = self.shelter = self.partner = self.begin = self.idle = self.asked = self.parked = None; self.moved = (t, 0); self.waited = 0.0; self.study = []
        self.load, self.to, self.phase, self.token = (m.get(x) for x in ('load', 'to', 'phase', 'token')); self.hand = self.sent = self.fit = None; self.handled = 0      # Phase 8: the running handling; since when it asks for its way to the second place; what the docking said about its own position

    left = property(lambda self: not self.r.stops or self.done > 0 and not (self.stop and self.stop[1] == 'place'))      # the station is behind it, and no second place with a load for it ahead
    stop = property(lambda self: self.r.stops[self.done] if self.done < len(self.r.stops) else None)


class Agent:
    """States: IDLE, BIDDING (for the hub), OFFERED (help to another robot), RESERVED, BUSY, RETURNING, TOWING, CHARGING; DISABLED (cannot drive, still talks), TOWED, REPAIR, CHECK; FAULT (out for good).
    send(message) to the hub, tell(message) to another robot, drive(mission, end): follow the path up to sample `end`, brake(): stop at once, hitch(command): own drawbar, neutral(on): let go of the wheels.
    site: made-up facts of the place that a robot only finds out there (how long the work really takes, broken tiles, an injected fault)."""

    def __init__(self, k, pct, send, drive, brake, tell=None, hitch=None, neutral=None, note=None, names=(), site=None, fork=None):
        self.fork, self.cargo, self.arm, self.rails, self.loose = fork, None, None, {}, None; self.weight = 1.0 if fork is None else 1+MODULE_KG/MASS      # Phase 8, only for a robot with a fork: fork(slide, lift) or fork(None) = hold still; the load on its deck; last readings of fork and rails; since when a deck switch is open
        nothing = lambda *a: None; self.busy = -99.0; self.k, self.send, self.drive, self.brake, self.hitch, self.neutral = k, send, drive, brake, hitch or nothing, neutral or nothing; c = CFG['robots'][k]; self.bay, self.law = c['bay'], c['controller']; self.skills = HUB['skills'][k]; self.state = 'IDLE'; self.kJ = self.real_kJ = pct/100*B['capacity_kJ']; self.load = Load()
        self.m = self.bid = self.offer = self.req = self.want = self.again = self.cause = self.t = self.pose = self.start = self.leave_by = self.down = None; self.n = self.count = self.bad = self.rounds = 0; self.low = False; self.asked = -9.0; self.no = 0; self.heard = -9.0; self.had = set(); self.slack = None; self.due = {'look': 0.0, 'heed': 0.0, 'route': 0.0, 'park': 0.0, 'shelter': 0.0}; self.fits = {}; self.pads = []; self.tried = {}; self.short = 0; self.shun = set()
        self.mail = Mail(k, tell or nothing, note or nothing); self.peers = [p for p in names if p != k]; self.net = {'traffic': [], 'wrecks': [], 'closed': []}; self.hazards = Hazards(); self.site = {'work': {}, 'tiles': [], 'fault': None, 'study': False, **(site or {})}

    pct = property(lambda self: 100*self.kJ/B['capacity_kJ'])                    # what the robot believes; everything it decides rests on this
    real_pct = property(lambda self: 100*self.real_kJ/B['capacity_kJ'])          # what the simulated battery really holds: the same as long as its meter answers. For physics and scoring only
    extra_W = property(lambda self: self.load.now)
    empty = property(lambda self: min(self.kJ, self.real_kJ) <= 0)

    def say(self, event, **kw):
        self.no += 1; self.send({'type': 'event', 'no': self.no, 'event': event, 'data': kw})

    def burn(self, joules, used=None, dt=.1, moving=False, meter=True, noise=0.0):
        """One step of the SIMULATED battery. joules: what the energy model expects of this robot; used: what it really takes, injected faults included. The robot is not told `used`: it reads its power meter, if that answers.
        noise: watts by which this reading is off. The bay carries every load, so only a robot on a trip empties its battery; the meter shows what it draws there as well."""
        used = joules if used is None else used; trip = self.m and self.state not in ('REPAIR', 'FAULT') and not (self.m.shelter is not None and self.m.r.station_id == 'REPAIR')
        if trip:
            self.real_kJ = max(0.0, self.real_kJ-used/1e3)
        if self.state != 'FAULT' and (news := self.load.read(used/dt+noise if meter else None, joules/dt, moving, dt)):
            self.say(news[0], task=self.m.task if self.m else None, pct=round(self.pct, 1), **news[1])
        if meter:
            self.kJ = self.real_kJ
        elif trip:
            self.kJ = max(0.0, self.kJ-(joules+self.load.assumed*dt)/1e3)

    def hear(self, m, t):
        """From the hub."""
        if self.state != 'FAULT' and hasattr(self, 'on_'+m['type']):
            getattr(self, 'on_'+m['type'])(m, t)

    def listen(self, m, t):
        """From another robot."""
        if self.state != 'FAULT' and (m := self.mail.hear(m, t)):
            getattr(self, 'peer_'+m['what'].lower())(m, t)

    # --- ways around what is known to be blocked
    def hits(self, r, after, skip=None):
        """First sample behind `after` where this route comes too close to a broken tile or to a robot that does not move any more, else None."""
        return self.meets(r, after, skip)[0]

    def meets(self, r, after, skip=None, final=False):
        """(that sample, what is there: the tile or the robot by name). final: only robots that are out for good count, not what may still be repaired, fetched or driven away."""
        found = []; out = {w['robot'] for w in self.net['wrecks']}; last = r.shelter if r.shelter is not None and after < r.shelter else r.last      # the way on from a shelter only matters once the robot wants to leave it
        for h in self.hazards.active(self.t or 0):
            if final and h['id'][4:] not in out:
                continue
            z = np.flatnonzero(apart(r.xy[after+1:last+1], h['box']) < (HZ['keep_robot_m'] if h['kind'] == 'robot' else HZ['keep_m'])) if h['id'] not in (skip, 'BOT-'+self.k) else ()
            if len(z):
                found.append((after+1+int(z[0]), h['id'][4:] if h['kind'] == 'robot' else h['id']))
        for w in self.net['wrecks']:                                             # a tow keeps the same extra distance as in the hub: otherwise it would offer a way for ever that the hub never gives
            z = np.flatnonzero(near(r, route(*keyed(w['key'])), SEP+WIDER*bool(r.spot))[0][(after+1)//S:last//S+1, w['from']//S:w['to']//S+1].any(1))
            if len(z):
                found.append((max(after+1, ((after+1)//S+int(z[0]))*S), w['robot']))
        return min(found, default=(None, None))

    def around(self, make, after=0, skip=None, final=False, seen=None):
        """make(closed) gives a route; more and more lanes are closed until it keeps clear of everything known. None = there is no way. seen: collects the names of what was in the way."""
        closed = set(self.net['closed'])
        for _ in range(40):
            r = make(tuple(sorted(closed))); z, what = self.meets(r, after, skip, final) if r else (None, None)
            if r is None or z is None:
                return r
            if seen is not None and what not in seen:
                seen.append(what)
            name = movement(r, z)                                                # in a junction only the way that comes too close: the lanes on its other side may be metres away
            if name in closed or name.startswith(('CHG', 'REPAIR')):
                return None
            closed.add(name)
        return None

    def closed_by(self, make, after=0, skip=None):
        """Why there is no way: ('wreck', names) if robots that are out for good are enough to close every road, else ('closed', names of tiles and robots): that can change again."""
        seen = []
        if self.around(make, after, skip, True, seen) is None:
            if not seen and after:                                               # it cannot turn where it stands, so what counts is what is on the way it has
                last = self.meets(self.m.r, after, skip, True)[1]; now = self.meets(self.m.r, after, skip)[1]; return ('wreck', [last]) if last else ('closed', [now] if now else [])
            return 'wreck' if seen else 'road', seen
        seen = []; self.around(make, after, skip, seen=seen); return 'closed', seen

    # --- what a job costs
    def quote(self, r, work_s, leaving=None, weight=None, draw_W=0.0):
        """The figures of a bid. leaving: this robot makes room at the station right away, because it hands its work over. worst_pct: what the battery shows at home if the waiting is as long as it hardly ever gets."""
        f = MEASURED[self.law]; out, home, worst = waiting(r, [{**o, 'service_s': 0.0} if o['robot'] == leaving else o for o in self.net['traffic']], work_s, f['time']); a = float(r.t[r.station])*f['time']; b = float(r.t[-1])*f['time']-a
        use = lambda w: (r.e[-1]*f['energy']*(weight or self.weight)+P_IDLE*(work_s+w)+draw_W*work_s+self.extra_W*(a+b+work_s+w)+self.load.held*(a+b))/1e3; kJ = use(out+home); bad = use(worst)+E['margin_kJ']+self.load.guard_kJ; left = lambda x: self.pct-100*x/B['capacity_kJ']; load = (self.extra_W*(a+b+work_s+worst)+self.load.held*(a+b))/1e3; guard = self.load.guard_kJ
        q = {'travel_s': a, 'service_s': work_s, 'home_s': b, 'waiting_s': out+home, 'error_m': f['error_m'], 'energy_kJ': kJ, 'before_pct': self.pct, 'after_pct': left(kJ), 'worst_wait_s': worst, 'worst_pct': left(bad), **({'load_kJ': load, 'guard_kJ': guard} if load+guard >= .001 else {})}; return {k: round(float(v), 3) for k, v in q.items()}, out

    def judge(self, job, by=None):
        """(code, reason) for staying out of this auction, or the bid. job kinds: task (hub auction); handover, assist, recovery (asked by another robot)."""
        if job.get('station') in DOCKS and self.k not in DOCK['robots']:
            return 'skill', 'has no docking camera'
        if (why := self.unfit(job)):
            return why
        fetch = job['kind'] == 'recovery'; make = (lambda c: route(self.bay, keyed(job['spot']), c)) if fetch else (lambda c: route(self.bay, job['station'], c)); r = job.get('avoid') and self.around(lambda c: make(tuple(sorted({*c, *job['avoid']}))), skip=job.get('hazard')) or self.around(make, skip=job.get('hazard'))
        if r is None:                                                            # 'closed': by a tile or by a robot that may still drive or be fetched, so asking again later makes sense
            why = fetch and refusal(self.bay, keyed(job['spot'])); code, who = ('wreck', []) if why else self.closed_by(make, 0, job.get('hazard'))
            return 'closed' if code == 'closed' else 'unreachable', why or f"no open road from {self.bay} to {job.get('place') if fetch else job['station']}"+(f" because of {', '.join(who)}" if who else '')
        if self.state != 'IDLE' and not (self.state == 'CHARGING' and job['kind'] != 'task'):
            what = {'RESERVED': 'reserved for', 'BUSY': 'busy with', 'RETURNING': 'going home after', 'TOWING': 'towing for'}.get(self.state, self.state.lower()+' during')
            return self.state.lower(), f"{self.state.lower()}, {self.pct:.0f} % of {B['charge_to_pct']} %" if self.state == 'CHARGING' else f'already offering help to {self.offer["to"]}' if self.state == 'OFFERED' else f'{what} {self.m.task}' if self.m else self.state.lower()
        if job.get('needs') and job['needs'] not in self.skills:
            return 'skill', f"cannot {job['needs']}"
        if job['kind'] == 'task' and 'tow' in self.skills and (self.t or 0)-self.busy <= P['again_s']+P['window_s'] and (who := self.waits_for_tow()):
            return 'kept', f'just free again: keeps itself ready for {who}, which asks every {P["again_s"]} s for a robot to fetch it'
        if self.load.lost:
            return 'meter', f'no reading from its battery for {self.load.blind:.0f} s'
        work = TOW['hitch_s']+TOW['drop_s'] if fetch else job['service_s']+job.get('joint_s', 0)*1.5; trip, more = r, None
        if job.get('load'):                                                      # the price and the battery count for both places, and as if the load were as heavy as allowed
            more = 1+(MODULE_KG+CHECK['rated_kg'])/MASS
            if job['phase'] == 'take' and (trip := self.around(lambda c: route(r.key, r.station, 'LOAD:'+job['to'], c), r.station)) is None:
                return 'closed', f"no open road from {job['station']} to {job['to']}"
        q, out = self.quote(trip, work, by if job['kind'] == 'handover' else None, more, PAY['draw_W'] if job.get('load') else 0.0); p = points(q)
        if q['worst_pct'] < B['reserve_pct']:
            return 'battery', self.ails()+f"{self.pct:.0f} % now, {q['after_pct']:.0f} % after the job, {q['worst_pct']:.0f} % if it has to wait long; reserve {B['reserve_pct']} %", q
        return {'total': round(sum(p.values()), 4), 'parts': {k: round(v, 4) for k, v in p.items()}, 'raw': q, 'distance_m': round(r.to_station, 2), 'eta_s': round(q['travel_s']+out, 1), 'key': r.key}

    # --- Phase 8: loads. The robot trusts only its own fork, its deck and the rails in front of it
    def unfit(self, job):
        """(code, reason) if this robot cannot do this job because of a load, else None. A robot with a load on its deck does nothing else before it has set it down."""
        if self.cargo and not (job.get('load') == self.cargo['load'] and job.get('phase') == 'bring'):
            return 'loaded', f"carries {self.cargo['load']}"
        if job.get('load') and self.fork is None:
            return 'skill', 'has no fork'
        if job.get('load') and job['phase'] == 'bring' and not self.cargo:
            return 'skill', f"{job['load']} is on another robot"

    def feel(self, reading, t):
        """The fork's own sensors: slide, lift, weight, both switches of the deck."""
        self.arm = {**reading, 't': t}

    def feel_rails(self, place, reading, t):
        self.rails[place] = {**reading, 't': t}

    stowed = property(lambda self: self.fork is None or self.arm is not None and (self.t or 0)-self.arm['t'] <= CHECK['silent_s'] and self.arm['slide'] <= PAY['fork']['stowed_m'] and self.arm['lift'] <= PAY['fork']['done_m'] and self.arm.get('support_stowed', False))      # only then may it drive

    def off_pad(self):
        """How far the fork would miss the load: (sideways, along, degrees). After a docking from the supervisor's own figures, taken at their worst; elsewhere from the robot's localisation."""
        m = self.m
        if m.fit:
            far, deg = m.fit; return (*aside(far, far, math.radians(abs(deg))), deg)
        x, y, w = self.spot(); g = G[m.r.station_id]['work']; a = math.radians(g[2]); u, v = x-g[0], y-g[1]; turn = math.remainder(w-a, 2*math.pi); return (*aside(u*math.cos(a)+v*math.sin(a), v*math.cos(a)-u*math.sin(a), turn), math.degrees(turn))

    def handle(self, t):
        """At a place, ten times a second: take or set down the load. Finished only when fork, deck and rails say so."""
        m = self.m; h = m.hand; at = m.r.station_id
        if h is None:
            if m.frozen:                                                         # given back, waits for the hub's answer
                return
            if m.sent is not None:
                return self.depart(t)
            m.hand = h = Handling('set' if self.cargo else 'take', self.fork, self.off_pad(), t); self.say('HANDLING', task=m.task, version=m.version, load=m.load, at=at, what=h.what, attempt=m.handled+1, aside_m=round(h.off[0], 3), along_m=round(h.off[1], 3), off_deg=round(h.off[2], 2))
        if (r := h.step(t, self.arm, self.rails.get(at))) is None:
            return
        m.hand = None; m.handled += 1; facts = {'load': m.load, 'at': at, 'seconds': r['seconds'], 'kg': r['kg']}
        if r['ok'] and h.what == 'take':
            self.cargo = {'load': m.load, 'token': m.token+1}; self.say('LOADED', task=m.task, version=m.version, token=m.token, **facts); m.token += 1; m.phase = 'bring'; m.service_s = PAY['plan_s']; m.sent = t; m.handled = 0; self.weight = 1+(MODULE_KG+CHECK['rated_kg'])/MASS; return
        if r['ok']:
            self.say('PLACED', task=m.task, version=m.version, token=m.token, **facts); self.cargo = None; self.weight = 1+MODULE_KG/MASS; m.finished = True; m.done = len(m.r.stops); self.state = 'RETURNING'; return
        self.say('HANDLING FAILED', task=m.task, version=m.version, what=h.what, code=r['code'], why=r['why'], aboard=r['aboard'], stowed=r['stowed'], **facts)
        if h.what == 'set' and not r['aboard']:
            return self.lose('it is neither on the deck nor confirmed on the rails', t)
        if not r['stowed'] or h.what == 'take' and (r['aboard'] or r['part']) and r['code'] != 'DECK TAKEN':
            why = f"{r['why']}: a person has to"; self.say('ABANDONED', why=why, needs='PERSON', pose=self.spot(), reasons={}); return self.fail(why)
        if m.cancelled or m.finished or m.frozen or m.handled < PAY['tries'] and r['code'] in AGAIN:      # work() goes on from here
            return
        self.unable(f"{h.what} failed at {at}: {r['why']}", t, 'load')

    def unable(self, why, t, code=None):
        """Gives a task with a load back to the hub. A load that is on the deck stays there and comes along home; only this robot can bring it later."""
        m = self.m; m.frozen = True; m.sent = None; self.say('CANNOT', task=m.task, why=why, pct=round(self.pct, 1), served_s=0.0, left_s=round(m.service_s, 1), **({'keeps': self.cargo['load']} if self.cargo else {})); self.park(why, t, code)

    def depart(self, t):
        """The load is on the deck: asks the hub for the way to its place, if that is open and the battery is enough for it and for the way home."""
        m = self.m
        if t < self.due['route']:
            return
        self.due['route'] = t+1.0; r = self.around(lambda c: route(m.r.key, m.i, 'LOAD:'+m.to, c), m.i)
        if r is None or t-m.sent > CHECK['leave_s']:
            return self.unable(f'no open road to {m.to}' if r is None else f"no way to {m.to} given within {CHECK['leave_s']} s", t)
        if (home := self.at_home(PAY['plan_s'], r)) < B['reserve_pct']:
            self.low = True; return self.unable(f"forecast {home:.0f} % at home after bringing {m.load} to {m.to}, reserve {B['reserve_pct']} %", t)
        self.send({'type': 'reroute', 'n': m.n, 'rev': m.rev, 'at': m.i, 'goal': 'LOAD:'+m.to, 'closed': r.key[3], 'why': f'brings {m.load}'})

    def lose(self, why, t):
        """The load is not where it should be. It may lie in front of the wheels, and nobody but a person can pick it up: stands still for good and tells everybody the place."""
        p, x = self.cargo['load'], self.spot(); m = self.m; self.cargo = None; self.loose = None; self.say('LOAD LOST', load=p, task=m.task if m else None, place=place(*x[:2]), pose=x, why=why, needs='PERSON'); self.report({'id': 'LOAD-'+p, 'version': 1, 'state': 'active', 'kind': 'lost load', 'box': [round(v, 3) for v in (x[0]-.5, x[1]-.5, x[0]+.5, x[1]+.5)], 'place': place(*x[:2]), 'source': 'deck switches', 'confidence': 1.0}, t)
        if self.state not in ('DISABLED', 'TOWED', 'REPAIR'):
            self.say('ABANDONED', why='lost its load: a person has to', needs='PERSON', pose=x, reasons={}); self.fail('lost its load: a person has to')

    def guard(self, t):
        """While nobody works the fork: is the load still on both rails of the deck? True = it is lost."""
        a = self.arm; well = a is not None and t-a['t'] <= CHECK['silent_s'] and a['left'] and a['right']; self.loose = None if well else self.loose if self.loose is not None else t
        if self.loose is None or t-self.loose <= (CHECK['lost_s'] if a is not None and t-a['t'] <= CHECK['silent_s'] else CHECK['silent_s']):
            return False
        self.lose('a switch of the deck is open' if a is not None and t-a['t'] <= CHECK['silent_s'] else 'no reading from the deck', t); return True

    def waits_for_tow(self):
        """A robot that cannot drive and that nobody is on his way to. Without this every free tower would get a new task at once, and the broken robot would ask in vain for minutes."""
        if any(route(*keyed(o['key'])).spot for o in self.net['traffic'] if o['i'] <= route(*keyed(o['key'])).station):
            return None
        out = {w['robot'] for w in self.net['wrecks']}; return next((h['id'][4:] for h in self.hazards.values() if h['id'].startswith('BOT-') and h['state'] == 'active' and h.get('place') != 'REPAIR' and h['id'][4:] not in out), None)

    # --- the hub's auctions
    def on_announce(self, m, t):
        self.net = {k: m[k] for k in ('traffic', 'wrecks', 'closed')}
        if self.state == 'BIDDING':                                              # the end of an older auction got lost
            self.state, self.bid = 'IDLE', None
        bid = self.judge({**m, 'kind': 'task', 'needs': None}); more = {}      # needs: what the second robot must be able to do, not this one
        if m.get('pair') and m['joint_s']:                                       # a job for two: could this robot be the second one?
            h = self.judge({'kind': 'assist', 'station': m['pair'], 'needs': m['needs'], 'service_s': 0.0, 'joint_s': m['joint_s']}); more = {'help': {'code': h[0], 'reason': h[1]} if isinstance(h, tuple) else {'code': 'yes', 'total': h['total'], 'eta_s': h['eta_s']}}
        if isinstance(bid, tuple):
            self.low |= bid[0] == 'battery'; self.send({'type': 'pass', 'auction': m['auction'], 'task': m['task'], 'code': bid[0], 'reason': bid[1], 'raw': bid[2] if len(bid) > 2 else None, **more})
        else:
            self.state, self.bid = 'BIDDING', {'type': 'bid', 'auction': m['auction'], 'task': m['task'], **bid, **more, 'expires': round(t+A['valid_s'], 2)}; self.send(self.bid)

    def on_award(self, m, t):
        if m['robot'] != self.k:
            return
        if self.state != 'BIDDING' or self.bid['auction'] != m['auction'] or t > self.bid['expires']:
            self.send({'type': 'refuse', 'auction': m['auction'], 'task': m['task'], 'reason': 'bid expired' if self.state == 'BIDDING' else f'already {self.state}'}); return
        self.begin('task', m, t); self.bid = None; self.send({'type': 'accept', 'auction': m['auction'], 'task': m['task'], 'version': m['version'], 'mission': self.n})

    def begin(self, kind, m, t):
        self.had.add((m['task'], m['version'])); self.n += 1; self.m = Mission(self.n, kind, m, route(*keyed(m['key'])), t); self.state = 'RESERVED'; self.want = self.leave_by = self.again = None; self.bad = self.short = 0; self.slack = None; self.tried = {}

    def on_closed(self, m, t):
        if self.state == 'BIDDING' and self.bid['auction'] <= m['auction']:
            self.state, self.bid = 'IDLE', None

    def on_release(self, m, t):
        """The hub does not know about this award (any more). Without its grant this robot cannot have moved."""
        if m['robot'] == self.k and self.state == 'RESERVED' and self.m.task == m['task'] and self.m.version == m['version'] and self.m.end is None:
            self.say('ABORTED', task=None, why=f"{m['task']} taken back by the hub before it left its bay"); self.state, self.m = 'IDLE', None

    def on_cancel(self, m, t):
        """The hub wants to cancel this task. First its own auction about it ends, then the hub is told; only then does the hub cancel. So nobody answers, wins or counts anything for a cancelled task."""
        x, q = self.m, self.req
        if q and (q['kind'] == 'handover' and q['job']['task'] == m['task'] or q['kind'] == 'assist' and x and x.task == m['task']):
            if q['phase'] == 'commit':                                           # the hub may already have changed the owner: first its answer to that, it asks again in half a second
                return
            self.say('CLOSED', auction=q['corr'], type=q['kind'], task=q['job']['task'], why='the task is cancelled'); self.close(q, t); self.req = None
        self.send({'type': 'cancelled', 'task': m['task']})
        if x and x.task == m['task'] and not x.left and not x.cancelled:         # the message is repeated until the hub has the answer
            self.again = None if self.state != 'DISABLED' else self.again        # no further round of an auction for it; a robot that cannot drive still has to be fetched
            if x.end is None:                                                    # still in its bay
                self.say('ABORTED', task=x.task); self.state, self.m = 'IDLE', None
            else:                                                                # no work any more: turns off at the next hold line, or passes the station if that is nearer
                x.cancelled = True; self.call_off('the task was cancelled', t); self.want = self.want or {'goal': 'home', 'why': 'task cancelled'}

    def on_battery_yield(self, m, t):
        """A held, unladen, unserved normal job may voluntarily requeue to let a stranded recovery get home.
        Hub's deadlock-safe candidate is a suggestion, not a drive grant. Recheck own mission/version, hazard, battery and path, then use the existing park/owner protocol.
        """
        x = self.m
        if m['robot'] != self.k or not x or t > m['until'] or (x.n,x.rev,x.task,x.version,x.i,x.auth) != (m['n'],m['rev'],m['task'],m['version'],m['hold'],m['hold']):return
        if x.kind not in ('task','handover') or x.busy or x.left or x.finished or x.cancelled or x.towing or x.load or self.cargo or x.hand or x.partner or x.joint_s or x.at is not None or x.served or self.req or x.parked or x.wait is None or t-x.wait < E['lead_s'] or not self.want or self.want.get('goal') != 'station' or self.hits(x.r,x.i) is None:return
        r = route(x.r.key,x.auth,'home',keyed(m['closed']))
        if r is None or self.hits(r,x.auth) is not None or self.reach(r,r.last,sum(self.waits(r)))-100*E['margin_kJ']/B['capacity_kJ'] < B['reserve_pct']:return
        # Promise to remain on this existing hold until owner acknowledgement; no stale goal or grant may move it.
        x.yielding = True; x.frozen = True; x.cap = x.auth; self.want = None
        self.say('BATTERY YIELD', task=x.task, version=x.version, for_robot=m['returner'], hold=x.auth, why='blocked by hazard; safe way home frees a stranded low-energy recovery')
        self.park('yields the blocked task for a stranded low-energy recovery',t)

    def on_out(self, m, t):
        if m['robot'] == self.k:
            self.fail('taken out by the hub')

    def on_estop(self, m, t):
        self.fail('fleet stop')

    def on_bay(self, m, t):
        if m['robot'] == self.k and self.state == 'IDLE' and self.pct < B['charge_to_pct']:      # an old copy of a permit can arrive when it is full
            self.state = 'CHARGING'; self.say('CHARGE', bay=self.bay, pct=round(self.pct, 1))

    def on_grants(self, m, t):
        if m['t'] < self.heard:                                                  # overtaken by a newer one
            return
        self.heard = m['t']; g = m['to'].get(self.k)
        if g and self.m and g[0] == self.m.n and g[1] == self.m.rev:             # a grant for an older version of the route means other places
            self.m.auth, self.m.who, self.m.where = g[2:]

    def on_beat(self, m, t):
        if 'traffic' in m:
            self.net = {k: m[k] for k in ('traffic', 'wrecks', 'closed')}
            self.pads = m.get('pads', self.pads)
            for h in m['hazards']:
                self.hazards.merge(h)

    def on_route(self, m, t):
        """The hub has exchanged the rest of this robot's route."""
        x = self.m
        if m['robot'] == self.k and x and x.n == m['n'] and m['rev'] > x.rev:
            x.r, x.rev, x.cap = route(*keyed(m['key'])), m['rev'], None; self.want = None
            if m['goal'].startswith('LOAD:'):                                    # the first place is done, the second one is an ordinary stop on the way home
                x.done = 1; x.at = x.sent = x.fit = None; x.docks = x.tries = 0; x.station = x.to
            self.say('REROUTED', task=x.task, rev=x.rev, key=x.r.key, why=m['why'], goal=m['goal'], closed=m['closed'])

    # --- asking the others for help. This robot runs the auction, the others answer it directly
    def ask(self, kind, t, rounds=1, **job):
        self.count += 1; corr = f'{self.k}-{kind[0].upper()}{self.count}'; job = {'kind': kind, 'corr': corr, **job}; self.again = None
        self.req = {'corr': corr, 'kind': kind, 'job': job, 'phase': 'offers', 'opened': t, 'closes': round(t+P['window_s'], 2), 'offers': {}, 'passes': {}, 'skip': {}, 'pick': None, 'confirm': 0.0, 'try': 0, 'round': rounds}
        self.say('ANNOUNCE', auction=corr, type=kind, by=self.k, round=rounds, **{k: v for k, v in job.items() if k not in ('kind', 'corr')})
        for p in self.peers:
            if p in {w['robot'] for w in self.net['wrecks']}:                    # out for good: it does not answer any more, and that is no reason to hope
                self.req['passes'][p] = 'fault'; self.say('PASS', who=p, auction=corr, type=kind, task=job.get('task'), code='fault', reason='out of service'); continue
            self.mail.post(t, p, 'HELP', corr, life=P['window_s']+2, version=job.get('version'), job=job, closes=self.req['closes'])

    def peer_help(self, m, t):
        bid = self.judge(m['job'], m['from']) if t <= m['closes']+.5 else ('late', 'the request came too late'); self.low |= bid[0] == 'battery' if isinstance(bid, tuple) else False
        if isinstance(bid, tuple):
            return self.mail.post(t, m['from'], 'DECLINE', m['corr'], code=bid[0], reason=bid[1], raw=bid[2] if len(bid) > 2 else None)
        self.offer = {'corr': m['corr'], 'to': m['from'], 'until': t+P['window_s']+3*P['answer_s'], 'was': self.state}; self.state = 'OFFERED'; self.mail.post(t, m['from'], 'OFFER', m['corr'], version=m['job'].get('version'), bid=bid)

    def mine(self, m, phase):
        return self.req and self.req['corr'] == m['corr'] and self.req['phase'] == phase

    def peer_offer(self, m, t):
        q = self.req
        if self.mine(m, 'offers') and m['from'] not in q['passes']:
            q['offers'][m['from']] = m['bid']; self.say('BID', who=m['from'], auction=q['corr'], type=q['kind'], task=q['job'].get('task'), **{k: v for k, v in m['bid'].items() if k != 'key'})
        else:
            self.mail.post(t, m['from'], 'CLOSED', m['corr'])

    def peer_decline(self, m, t):
        q = self.req
        if self.mine(m, 'offers') and m['from'] not in q['offers']:
            q['passes'][m['from']] = m['code']; self.say('PASS', who=m['from'], auction=q['corr'], type=q['kind'], task=q['job'].get('task'), code=m['code'], reason=m['reason'], **({'raw': m['raw']} if m.get('raw') else {}))

    def choose(self, t):
        q = self.req; free = sorted((b['total'], p) for p, b in q['offers'].items() if p not in q['skip'])
        if not free:
            self.say('NOBODY', auction=q['corr'], type=q['kind'], task=q['job'].get('task'), reasons={**q['passes'], **{p: 'withdrawn' for p in q['skip']}}); self.close(q, t); self.req = None; return self.nobody(q, t)
        total, p = free[0]; q.update(pick=p, phase='chosen', confirm=t+P['answer_s']); q['try'] += 1
        self.say('AWARD', who=p, auction=q['corr'], type=q['kind'], task=q['job'].get('task'), station=q['job'].get('station'), policy='cost', value=total, bids=len(q['offers']), after_s=round(t-q['opened'], 2)); self.mail.post(t, p, 'CHOSEN', q['corr'], life=P['answer_s'], version=q['job'].get('version'), left_s=q['job'].get('service_s'))

    def close(self, q, t, but=None):
        self.mail.forget(q['corr'])
        for p in q['offers']:
            if p != but:
                self.mail.post(t, p, 'CLOSED', q['corr'])

    def peer_chosen(self, m, t):
        if self.state == 'OFFERED' and self.offer['corr'] == m['corr'] and t < self.offer['until']:
            self.offer['until'] = t+4*P['answer_s']; self.mail.post(t, m['from'], 'AGREED', m['corr'], version=m['version'], left_s=m['left_s'])
        else:
            self.mail.post(t, m['from'], 'SORRY', m['corr'], why=f'no longer free: {self.state}')

    def peer_agreed(self, m, t):
        if self.mine(m, 'chosen') and self.req['pick'] == m['from']:
            self.commit(t)

    def peer_sorry(self, m, t):
        if self.mine(m, 'chosen') and self.req['pick'] == m['from']:
            self.pass_over(m['why'], t)

    def pass_over(self, why, t):
        q = self.req; q['skip'][q['pick']] = why; self.say('WITHDRAWN', who=q['pick'], auction=q['corr'], type=q['kind'], task=q['job'].get('task'), why=why); self.choose(t)

    def commit(self, t):
        """Ask the hub to make the change of owner final. The same request may arrive twice; it gets the same answer."""
        q = self.req; q.update(phase='commit', confirm=t+P['answer_s']); j = q['job']
        self.send({'type': 'commit', 'corr': q['corr'], 'try': q['try'], 'kind': q['kind'], 'task': j.get('task'), 'version': j.get('version'), 'to': q['pick'], 'station': j.get('station'), 'left_s': j.get('service_s'), 'served_s': j.get('served_s', 0.0), 'known': j.get('known', True), 'joint_s': j.get('joint_s', 0.0), 'pair': j.get('pair'), 'needs': j.get('needs') if q['kind'] == 'handover' else None, 'key': q['offers'][q['pick']]['key'], 'priority': j.get('priority')})

    def peer_closed(self, m, t):
        if self.state == 'OFFERED' and self.offer['corr'] == m['corr']:
            self.state, self.offer = self.offer['was'], None

    def on_owner(self, m, t):
        """The hub's word on who owns a job from now on."""
        q, x = self.req, self.m
        if m['to'] == self.k:
            if x and x.task == m['task'] and x.version == m['version']:          # the hub has not heard the answer yet
                return self.send({'type': 'accept', 'auction': m['corr'], 'task': m['task'], 'version': m['version'], 'mission': x.n})
            if (m['task'], m['version']) in self.had:                            # an old copy: this job is long finished
                return
            if self.state not in ('OFFERED', 'IDLE', 'CHARGING'):
                return self.send({'type': 'refuse', 'auction': m['corr'], 'task': m['task'], 'version': m['version'], 'reason': f'already {self.state}'})
            self.offer = None; self.begin(m['kind'], {**m, 'other': m['from']}, t); self.send({'type': 'accept', 'auction': m['corr'], 'task': m['task'], 'version': m['version'], 'mission': self.n})
        elif self.state == 'OFFERED' and self.offer['corr'] == m['corr']:
            self.state, self.offer = self.offer['was'], None
        if m['from'] == self.k and x and (q and q['corr'] == m['corr'] or m['to'] is None and x.task == m['task'] and x.version == m['version']-1):
            if q and q['corr'] == m['corr']:
                self.close(q, t, m['to']); self.req = None
            if m['kind'] == 'assist':
                x.partner = m['to']; x.asked = m['task']
            elif m['kind'] == 'recovery':
                x.partner = m['to']; x.asked = m['task']
            elif not x.finished:                                                 # the task belongs to somebody else, or waits in the hub's list
                x.finished = True; x.yielding = False; self.leave(t); self.say('RELEASED', task=m['task'], version=m['version'], to=m['to'], served_s=round(x.served, 1), left_s=m['left_s'], place=place(*self.spot()[:2]))

    def on_refused(self, m, t):
        if self.req and self.req['corr'] == m['corr'] and self.req['try'] == m['try'] and self.req['phase'] == 'commit':
            if 'the repair bay is taken' in m['why']:                            # that time does not count as waiting in vain
                self.down = t
            if m.get('avoid'):                                                   # the next call asks for a way round that place, the one after it for any way again
                self.shun |= {m['avoid'], *self.req['job'].get('avoid', ())}
            self.pass_over(m['why'], t)

    def on_lost(self, m, t):
        """The robot that had taken over a helper or recovery job has given it up."""
        x = self.m
        if x and m['to'] == self.k and x.partner == m['who'] and x.asked == m['task']:
            x.partner = None; x.ready = False; x.begin = None; self.again = self.again or (t+2, 1, 'recovery' if self.state == 'DISABLED' else 'assist')

    def nobody(self, q, t):
        """No robot can help right now."""
        x = self.m; soon = {*q['passes'].values(), *(['silent'] if q['skip'] else [])} & {'silent', 'bidding', 'offered'}
        if q['kind'] == 'handover':
            if soon and q['round'] < P['rounds']:
                self.again = t+1.5, q['round']+1, 'handover'
            elif not x.finished:
                self.park('no other robot can take over', t)
        elif q['kind'] == 'assist':
            hope = {*q['passes'].values()}-{'skill', 'fault', 'unreachable'} or q['skip']; self.again = t+P['again_s'], q['round']+1, 'assist'
            if not hope and q['round'] >= P['rounds']:                           # nobody here will ever be able to: gives the job back, by the next turn or at the station
                x.frozen = True; self.again = None; self.say('CANNOT', task=x.task, why=f'nobody here can {x.needs}', pct=round(self.pct, 1), served_s=round(x.served, 1), left_s=round(x.service_s-x.served, 1), joint_left_s=x.joint_s); self.park(f'nobody here can {x.needs}', t, 'partner')
        elif (n := q['round']+(not ({*q['passes'].values()}-{'skill', 'fault', 'unreachable'} or q['skip']))) <= P['give_up'] and t-self.down < P['patience_s']:      # busy or empty robots may come later: only rounds in which nobody could ever come are counted
            self.again = t+P['again_s'], n, 'recovery'
        else:
            self.say('ABANDONED', why='no robot can fetch it: a person has to', needs='PERSON', pose=self.spot(), reasons=q['passes']); self.fail('cannot drive and cannot be fetched: a person has to')

    def park(self, why, t, code=None):
        """Hand what is left of the task back to the hub's list. Repeated until the hub confirms. code 'partner': only the second robot was missing."""
        x = self.m; self.due['park'] = t+1.0; x.parked = why; x.lacks = code or x.lacks; self.send({'type': 'park', 'code': x.lacks, 'corr': f'{self.k}-P{x.n}', 'task': x.task, 'version': x.version, 'left_s': round(x.service_s-x.served, 2), 'served_s': round(x.served, 2), 'known': x.known, 'why': why})

    def auction(self, t):
        q = self.req
        if q['phase'] == 'offers' and (t >= q['closes'] or len(q['offers'])+len(q['passes']) == len(self.peers)):
            for p in self.peers:
                if p not in q['offers'] and p not in q['passes']:
                    q['passes'][p] = 'silent'; self.say('PASS', who=p, auction=q['corr'], type=q['kind'], task=q['job'].get('task'), code='silent', reason='no answer in time')
            self.choose(t)
        elif q['phase'] == 'chosen' and t > q['confirm']:
            self.pass_over('did not confirm', t)
        elif q['phase'] == 'commit' and t > q['confirm']:
            self.commit(t)

    def spot(self):
        """Where the robot stands, by its own localisation."""
        if self.pose:
            return tuple(round(float(v), 3) for v in self.pose)
        m = self.m; return (*map(float, m.r.xy[m.i].round(3)), round(float(m.r.yaw[m.i]), 3)) if m else (*map(float, Parked(self.bay).xy[0]), -1.571)

    # --- battery: can this trip still end at home above the reserve?
    def ails(self):
        """The battery fault it reckons with, in words, for its refusals."""
        d = self.load; w = [f'{d.now:.0f} W extra load']*(d.now >= 1)+[f'{d.held:.0f} W more when driving']*(d.held >= 1)+[f'{d.guard_kJ:.1f} kJ margin']*(d.guard_kJ >= .05); return ', '.join(w)+': ' if w else ''

    def at_home(self, work_s, r=None):
        """Battery at home in percent if the robot works this many seconds more and then waits as long as it hardly ever has to."""
        m, f = self.m, MEASURED[self.law]; r = r or m.r; _, _, w = waiting(r, [o for o in self.net['traffic'] if o['robot'] not in (self.k, m.other)], work_s, f['time'], m.i, m.left); s = float(r.t[-1]-r.t[m.i])*f['time']+work_s+w
        return self.pct-100*((r.e[-1]-r.e[m.i])*f['energy']*self.weight+P_IDLE*(work_s+w)+PAY['draw_W']*work_s*bool(m.load)+self.extra_W*s+1e3*E['margin_kJ'])/1e3/B['capacity_kJ']

    def enough(self):
        """In the repair bay, whose charger all broken robots share: may it leave? Fetched because of its battery: full if it ever measured an extra load or has no readings, because the load that emptied it may come back; otherwise as soon as the forecast says that it gets home above the reserve even at worst."""
        low = 'battery' in self.cause; return self.real_pct >= REPAIR['charge_to_pct'] and not (low and (self.load.times or self.load.blind or self.at_home(0) < B['reserve_pct']))

    def reach(self, r, to, wait_s):
        """Battery in percent when it gets to sample `to` of this route, if it waits so long on the way."""
        i, f = self.m.i, MEASURED[self.law]; s = float(r.t[to]-r.t[i])*f['time']; return self.pct-100*((r.e[to]-r.e[i])*f['energy']*self.weight+P_IDLE*wait_s+self.extra_W*(s+wait_s)+self.load.held*s)/1e3/B['capacity_kJ']

    def waits(self, r):
        """Typical wait on this route from here on: (to its next stop, from there home)"""
        m = self.m; return waiting(r, [o for o in self.net['traffic'] if o['robot'] not in (self.k, m.other)], 0.0, MEASURED[self.law]['time'], m.i, m.left)[:2]

    def stranded_returner(self, t):
        """An abandoned unladen recovery has actual sustained wait and a measured abnormal battery load.
        Report only current observations; its unknown future load duration is never supplied to the controller.
        """
        x = self.m
        return bool(x and x.kind == 'recovery' and (x.left or x.finished or x.cancelled) and not x.towing and not x.load and not self.cargo and not x.busy and x.wait is not None and x.who and t-x.wait >= E['lead_s'] and (self.load.on or self.load.lost))

    def refuge(self, h):
        """The best place off the lanes that it can still reach if it leaves its route at sample h: the repair bay, because of its charger. A free pad, the one where most battery is left, only if the way home is closed or the battery would not last
        even without any waiting: on a pad it can only hope that the load ends. (place, route) or None."""
        m = self.m; hope = self.hits(m.r, m.i) is None and self.reach(m.r, m.r.last, 0.0) > E['stop_pct']; at = m.r.xy[h]; free = [p for p in self.pads if self.t >= self.tried.get(p, 0) and (p == 'REPAIR' or not hope)]; pads = sorted((p for p in free if p != 'REPAIR'), key=lambda p: math.dist(G[p]['work'][:2], at))[:SHELTER['nearest']]; best = []
        for p in ['REPAIR']*('REPAIR' in free)+pads:
            r = self.around(lambda c: route(m.r.key, h, p, c), h)
            if r is None or r.stops[m.done:] != [(r.shelter, 'shelter')]:
                continue
            left = self.reach(r, r.shelter, sum(self.waits(r)) if m.left else self.waits(r)[0])
            if left >= E['stop_pct']+SHELTER['margin_pct']:
                if p == 'REPAIR':
                    return p, r
                best.append((left, p, r))
        return max(best, key=lambda x: x[0])[1:] if best else None

    def turn_off(self, h, t):
        """Ask the hub for the way to a shelter. False = there is none."""
        got = self.refuge(h); m = self.m
        if got:
            self.tried[got[0]] = t+4; self.send({'type': 'reroute', 'n': m.n, 'rev': m.rev, 'at': h, 'goal': got[0], 'closed': got[1].key[3], 'why': self.want['why']})      # refused: the next one is tried
        return bool(got)

    def sheltered(self, t):
        """Off the lanes. Goes home as soon as a road is open and the battery is enough: at a charger even at worst, elsewhere with the usual waiting."""
        m = self.m; i = m.i
        if t < self.due['look']:
            return
        self.due['look'] = t+1.0; r = m.r if self.hits(m.r, i) is None else self.around(lambda c: route(m.r.key, i, 'home', c), i)
        if r is None:
            self.short = 0; code, who = self.closed_by(lambda c: route(m.r.key, i, 'home', c), i)
            if self.want != (code, who):
                self.want = code, who; self.say('BLOCKED', task=m.task, at=m.r.station_id, code=code, by=who, why=f"no open road home because of {', '.join(who) or 'closed roads'}; waits off the lanes"+('' if code == 'closed' else ', nobody can clear that'))
            return
        if self.want:
            self.want = None; self.say('FREE AGAIN', task=m.task)
        f = MEASURED[self.law]; plug = m.r.station_id == 'REPAIR'; w = max(sum(self.waits(r)), waiting(r, self.net['traffic'], 0.0, f['time'], i, True)[2]*plug); home = self.reach(r, r.last, w)-100*E['margin_kJ']/B['capacity_kJ']      # at worst only where there is a charger: elsewhere the battery just gets lower, so it goes as soon as it gets home with the usual waiting, the same forecast that sent it here
        self.short = self.short+1 if home >= B['reserve_pct'] and not self.load.lost and (not plug or self.pct >= REPAIR['charge_to_pct']) else 0
        m.full = (m.full or t) if plug and not self.short and self.real_pct >= B['charge_to_pct']-1 else None
        if m.full and t-m.full > RULE['wait_limit_s']:                           # the charger says full, and it is still not enough: waiting does not help any more
            why = 'does not get home even with a full battery: a person has to'; self.say('ABANDONED', why=why, needs='PERSON', pose=self.spot(), reasons={}); return self.fail(why)
        if self.short >= 2:
            if r is not m.r:
                self.send({'type': 'reroute', 'n': m.n, 'rev': m.rev, 'at': i, 'goal': 'home', 'closed': r.key[3], 'why': 'leaves its shelter'}); return
            self.short = 0; self.bad = 0; m.shelter = None; m.done += 1; self.say('LEAVES SHELTER', place=m.r.station_id, pct=round(self.pct, 1), home_pct=round(home, 1), stayed_s=round(t-m.at, 1))

    def to_do(self):
        """Seconds of work left at the station."""
        m = self.m
        if m.left or m.finished or m.cancelled:
            return 0.0
        return TOW['hitch_s']+TOW['drop_s'] if m.kind == 'recovery' else m.service_s-m.served+m.joint_s*(1.5 if m.begin is None else 1)

    def look_ahead(self, t):
        """Once a second: the forecast for the rest of the trip, and what follows from it."""
        m = self.m; bare = self.at_home(0); self.slack = round((self.at_home(self.to_do()) if m.at is None else bare)-B['reserve_pct'], 2)
        if (m.left or m.finished or m.cancelled) and not m.towing and m.i < m.r.last and m.r.shelter is None:      # nothing left to do but to get home: will it, if the waiting is as long as usual?
            likely = self.reach(m.r, m.r.last, sum(self.waits(m.r)))-100*E['margin_kJ']/B['capacity_kJ']; self.short = self.short+1 if likely < B['reserve_pct'] else 0
            if self.short == 2:
                self.say('SHORT', task=m.task, pct=round(self.pct, 1), home_pct=round(likely, 1), why=f'would probably come home with {likely:.0f} %, reserve {B["reserve_pct"]} %')
            if self.short >= 2 and not self.want and t >= self.due['shelter']:
                self.due['shelter'] = t+SHELTER['again_s']; self.want = {'goal': 'shelter', 'why': f'battery: {likely:.0f} % at home'}
        if m.left or m.finished or m.cancelled or m.towing:                      # a tower with a robot on its drawbar cannot do better than go on: the repair bay lies on its way home. The stop just above the reserve stays
            self.leave_by = None; return
        spare = (bare-B['reserve_pct'])/100*B['capacity_kJ']*1e3/(P_IDLE+max(0, self.extra_W)); self.leave_by = t+spare
        if m.at is None:                                                         # on the way out: would it get home if it only drove there and back?
            self.bad = self.bad+1 if bare < B['reserve_pct'] else 0; short = self.bad >= 2
        else:
            short = self.to_do() > spare and spare < E['lead_s']
            if short and not self.load.lost and (rest := self.to_do()) <= P['window_s']+P['answer_s']:      # finding somebody else takes longer than the rest of the work: finishes it, if it gets home above the reserve with the usual waiting
                short = self.reach(m.r, m.r.last, sum(self.waits(m.r)))-100*(E['margin_kJ']+rest*(P_IDLE+max(0, self.extra_W))/1e3)/B['capacity_kJ'] < B['reserve_pct']
        if m.load and (short or self.load.lost) and not (m.hand or m.sent is not None or m.parked or m.frozen):      # nobody else can take over a load
            self.low = True; return self.unable(f'no reading from its battery for {self.load.blind:.0f} s' if self.load.lost else f"forecast {bare:.0f} % at home, reserve {B['reserve_pct']} %", t)
        if not m.load and (short or self.load.lost) and not self.req and not self.again and not m.parked:      # parked: already given back, the hub has only not confirmed it yet
            why = f'no reading from its battery for {self.load.blind:.0f} s' if self.load.lost else f"forecast {bare:.0f} % at home after leaving now, reserve {B['reserve_pct']} %"
            if m.kind in ('task', 'handover'):
                self.hand_over(why, t)
            else:
                self.give_up(why, t)

    def hand_over(self, why, t, rounds=1):
        """Freeze the work and look for somebody to finish it."""
        m = self.m; m.frozen = True; self.why = why; self.say('LOW' if 'forecast' in why else 'CANNOT', task=m.task, why=why, pct=round(self.pct, 1), served_s=round(m.served, 1), left_s=round(m.service_s-m.served, 1), leave_by=self.leave_by and round(self.leave_by, 1)); self.call_off('hands the task over', t)
        self.ask('handover', t, rounds, task=m.task, version=m.version, station=m.station, service_s=round(m.service_s-m.served, 2), served_s=round(m.served, 2), joint_s=m.joint_s, pair=m.pair, needs=None, known=m.known, place=place(*self.spot()[:2]), pose=self.spot(), pct=round(self.pct, 1), leave_by=self.leave_by and round(self.leave_by, 1), floor=[m.i, m.auth], why=why)

    def leave(self, t):
        """Nothing left to do here: home, by the next possible turn if the station is still ahead."""
        m = self.m
        if m.at is not None:
            m.done = m.done+1 if m.stop and m.stop[1] == 'place' else max(m.done, 1); self.state = 'RETURNING'
        elif m.end is None:
            self.say('ABORTED', task=None, why='the task went to somebody else before this robot left its bay'); self.state, self.m = 'IDLE', None
        else:
            self.want = {'goal': 'home', 'why': 'nothing left to do at the station'}

    def give_up(self, why, t):
        """A helper or tower cannot do what it promised."""
        m = self.m
        if not m.cancelled:
            m.cancelled = True; self.say('GIVES UP', task=m.task, version=m.version, other=m.other, why=why); self.mail.post(t, m.other, 'CALL_OFF', m.task, why=why); self.leave(t)

    def call_off(self, why, t):
        """Tell the helper of a joint job that it is not needed any more."""
        m = self.m
        if m.partner and m.kind in ('task', 'handover') and not (m.asked or '').startswith('REC-'):      # the partner of a robot that cannot drive is its tower: that one still has to come
            self.mail.post(t, m.partner, 'CALL_OFF', m.asked, why=why); m.partner = None; m.ready = False
        if self.req and self.req['kind'] == 'assist':
            self.say('CLOSED', auction=self.req['corr'], type='assist', task=self.req['job'].get('task'), why=why); self.close(self.req, t); self.req = None

    def peer_call_off(self, m, t):
        x = self.m
        if x and x.other == m['from'] and x.task == m['corr'] and not x.left:                       # the robot that asked does not need this one any more
            x.cancelled = True; self.say('CALLED OFF', task=x.task, version=x.version, why=m['why']); self.leave(t)
        elif x and x.partner == m['from']:
            x.partner = None; x.ready = False; x.begin = None; self.again = self.again or (t+2, 1, 'recovery' if self.state == 'DISABLED' else 'assist')

    # --- a joint job: both have to be there, then both work at the same time. The work itself is simulated
    def peer_in_place(self, m, t):
        if self.m and self.m.partner == m['from']:
            self.m.ready = True

    def peer_begin(self, m, t):
        if self.m and self.m.other == m['from'] and self.m.task == m['corr']:
            self.m.begin = m['start']

    def peer_part_done(self, m, t):
        if self.m and self.m.partner == m['from']:
            self.m.idle = 'part done'

    def work(self, t, dt):
        """At the station, ten times a second."""
        m = self.m
        if m.load and (m.hand or not (m.cancelled or m.finished)):               # a handling that has begun comes to its end first, even if the task is cancelled
            return self.handle(t)
        if m.cancelled or m.finished:
            return self.leave(t)
        if m.kind == 'assist':
            if m.begin is None:
                if t-m.at > HUB['joint']['patience_s']:
                    self.give_up('the other robot did not come', t)
                return
            if t >= m.begin+m.joint_s:
                m.served = m.joint_s; self.mail.post(t, m.other, 'PART_DONE', m.task, seconds=m.joint_s); self.served(t)
            return
        if m.frozen:
            return
        if m.served < m.service_s:
            m.served = min(m.service_s, m.served+dt); return
        if m.joint_s:
            if m.idle is None:
                m.idle = t; self.say('WAITS FOR HELPER', task=m.task, helper=m.partner, needs=m.needs)
            if m.begin is None and m.partner and m.ready:
                m.begin = round(t+1.0, 2); self.mail.post(t, m.partner, 'BEGIN', m.asked, start=m.begin, seconds=m.joint_s); self.say('JOINT WORK', task=m.task, helper=m.partner, start=m.begin, seconds=m.joint_s)
            elif m.begin is None and t-m.idle > HUB['joint']['patience_s'] and not self.req:
                m.frozen = True; self.say('CANNOT', task=m.task, why='no helper came', pct=round(self.pct, 1), served_s=round(m.served, 1), left_s=0.0, joint_left_s=m.joint_s); self.call_off('waited too long', t); self.park('no helper came', t, 'partner')
            if m.idle != 'part done' or t < m.begin+m.joint_s:
                return
        self.served(t)

    def served(self, t):
        m = self.m; m.finished = True; m.done = 1; self.state = 'RETURNING'; self.say('SERVED', station=m.station, task=m.task, version=m.version, served_s=round(m.served, 2), joint_s=m.joint_s if m.kind != 'assist' else 0.0, helper=m.partner)

    # --- hazards
    def sense(self, t):
        """SIMULATED tile sensor: the scenario knows where broken tiles are; a robot learns of one only within range and ahead of it."""
        if not self.pose or self.state in ('IDLE', 'CHARGING', 'BIDDING', 'OFFERED'):
            return
        x, y, w = self.pose
        for z in self.site['tiles']:
            c = (z['box'][0]+z['box'][2])/2-x, (z['box'][1]+z['box'][3])/2-y; far = math.hypot(*c); old = self.hazards.get(z['id']); here = t-(self.start or t)
            if far < HZ['range_m'] and abs((math.atan2(c[1], c[0])-w+math.pi) % (2*math.pi)-math.pi) < math.radians(HZ['half_angle_deg']) and z['from_s'] <= here and (not z.get('until_s') or here < z['until_s']) and (old is None or t >= old['expires'] or old['state'] == 'cleared' and old['source'] != 'maintenance'):
                self.report({'id': z['id'], 'version': (old['version'] if old else 0)+1, 'state': 'active', 'kind': 'broken tile', 'box': z['box'], 'place': place((z['box'][0]+z['box'][2])/2, (z['box'][1]+z['box'][3])/2), 'source': 'simulated tile sensor', 'confidence': HZ['confidence'], 'seen_from_m': round(far, 2)}, t)

    def report(self, h, t):
        """New knowledge about a hazard: note it, tell every other robot directly, and the hub."""
        h = {**h, 't': round(t, 2), 'expires': round(t+HZ['valid_s'], 1), 'by': self.k}; self.hazards.merge(h); self.send({'type': 'hazard', 'hazard': h})
        for p in self.peers:
            self.mail.post(t, p, 'HAZARD', h['id'], life=20, version=h['version'], hazard=h)

    def peer_hazard(self, m, t):
        if self.hazards.merge(m['hazard']):
            self.due['heed'] = 0.0

    def heed(self, t):
        """Twice a second: does the rest of the way lead into something known to be blocked? Then stop short of it and look for another way."""
        m = self.m; z = self.hits(m.r, m.i, 'BOT-'+str(m.other) if m.kind == 'recovery' else None)
        if m.end is None and m.kind != 'reentry':                                # still in the bay: give the job back, the next auction plans anew. A repaired robot has not set off either, but stands in the repair bay: it waits there or finds another way
            if z is not None:
                self.say('ABORTED', task=m.task, version=m.version, why='the way is blocked'); self.state, self.m = 'IDLE', None
            return
        if z is None:
            if m.cap is not None and not self.want:
                m.cap = None; self.say('FREE AGAIN', task=m.task)
            return
        if z <= max(m.auth, m.end or 0) and (m.cap is None or m.cap >= z):
            ok = [h for h in m.r.holds if m.i+BRAKING <= h < z]; soon = m.i+min(BRAKING//2, m.i-m.r.sec[m.sec][0]+2); cap = max(ok) if ok else max(soon, min(z-2, m.i+BRAKING))      # a robot that has only just set off needs hardly any room to stop
            if m.cap is None or cap < m.cap:                                     # a stop once set never moves forward
                m.cap = cap; self.say('STOPS SHORT', task=m.task, at=place(*map(float, m.r.xy[m.cap])), before=place(*map(float, m.r.xy[z])))
        if not self.want:
            what = next((h['id'] for h in self.hazards.active(t) if apart(m.r.xy[z], h['box']) < 1), 'a broken robot'); self.want = {'goal': 'shelter' if m.r.shelter is not None and not m.i > m.r.shelter else 'home' if m.left or m.finished or m.cancelled else 'station', 'why': what}

    def another_way(self, t):
        """Ask the hub to exchange the rest of the route."""
        m = self.m; h = m.auth if m.cap is None else min(m.auth, m.cap); goal = self.want['goal']; self.due['route'] = t+1.0
        if m.i > h or h == 0 or m.kind == 'recovery' and m.done < 2 and goal == 'home' and m.at is not None:
            return
        if goal == 'shelter' or goal == 'home' and self.short >= 2:
            if self.turn_off(h, t):
                return
            if goal == 'shelter' and self.hits(m.r, m.i) is None:                # none within reach at the moment, but the way is open: goes on
                self.want = None; return
            goal = 'home'
        if goal == 'home' and m.stop and h == m.stop[0] and not m.left and self.hits(m.r, h) is None:                                      # already committed to the station: passes it without working
            self.want = None; return
        r = self.around(lambda c: route(m.r.key, h, goal, c), h)
        if r is not None:
            self.send({'type': 'reroute', 'n': m.n, 'rev': m.rev, 'at': h, 'goal': goal, 'closed': r.key[3], 'why': self.want['why']}); return
        if goal == 'station':
            why = f"no open road to {m.station}"
            if m.kind in ('task', 'handover'):
                if not m.finished and not self.req:
                    m.frozen = True; self.call_off(why, t); self.say('CANNOT', task=m.task, why=why, pct=round(self.pct, 1), served_s=round(m.served, 1), left_s=round(m.service_s-m.served, 1)); self.park(why, t)
            else:
                self.give_up(why, t)
            self.want = {'goal': 'home', 'why': self.want['why']}
        elif self.hits(m.r, m.i) is None:                                        # no turn possible here, but the old way is open: passes the station without working
            self.want = m.cap = None; self.say('FREE AGAIN', task=m.task)
        elif not (m.kind == 'recovery' and m.towing) and self.turn_off(h, t):      # no way home: waits off the lanes, in nobody's way
            return
        else:
            code, who = self.closed_by(lambda c: route(m.r.key, h, 'home', c), h)
            if self.want.get('told') != (code, who):
                self.want['told'] = code, who; self.say('BLOCKED', task=m.task, at=place(*self.spot()[:2]), code=code, by=who, why=f"no open road home because of {', '.join(who) or 'closed roads'}; waits"+('' if code == 'closed' else ', nobody can clear that'))

    # --- out of order, fetched, repaired
    def broken(self, t):
        """An injected drive fault: at a place on a lane (whoever gets there first), after some seconds of work, or at a time."""
        f, m = self.site['fault'], self.m
        for f in f if isinstance(f, list) else [f] if f else []:
            if f.get('robot', self.k) != self.k or t-(self.start or t) < f.get('after_s', 0) or any(h.get('fault') == f['id'] for h in self.hazards.values()) or (m.towing or m.kind in ('recovery', 'reentry')) and not f.get('any'):
                continue
            if 'lane' in f:
                x, y, w = self.spot(); hit = lane_at(*map(float, m.r.xy[m.i]), float(m.r.yaw[m.i]), 1.5) == f['lane'] and m.busy
                if not hit or (x-f['at'][0])*math.cos(f['yaw'])+(y-f['at'][1])*math.sin(f['yaw']) < 0:
                    continue
            elif 'served_s' in f and (m.task != f.get('task', m.task) or m.at is None or m.served < f['served_s']):
                continue
            elif f.get('oblique') and (not m.busy or abs(math.remainder(self.spot()[2], math.pi/2)) < .4):      # in the middle of a turn, more than 23 degrees off every lane
                continue
            self.disable('drive motors failed (injected fault)', t, f['id']); return True

    def disable(self, cause, t, fault=None):
        """This robot cannot or must not drive any more. It still thinks and talks: releases its work, warns the others, asks to be fetched."""
        m = self.m; m.i = self.nearest() if m.sec == m.r.dock else m.i; self.brake(); self.state, self.cause, self.down = 'DISABLED', cause, t; self.fault = fault; m.busy = False; m.wait = None; self.want = None; shut = {}
        if self.req and self.req['kind'] != 'recovery':
            shut = {'closes': self.req['corr']}; self.close(self.req, t); self.req = None      # the log has to say so too
        own = m.kind in ('task', 'handover') and not m.finished
        if m.kind in ('assist', 'recovery') and not m.left:
            self.mail.post(t, m.other, 'CALL_OFF', m.task, why=cause)
        if m.towing:                                                             # whoever hangs on it has to be fetched by somebody else
            m.towing = False; m.done = 2; self.hitch('release'); self.mail.post(t, m.other, 'TOW_BROKE', m.task)
        self.call_off(cause, t); self.again = None; m.frozen = True; self.send({'type': 'disabled', 'n': m.n, 'cause': cause, 'task': m.task if own else None, 'version': m.version, 'left_s': round(m.service_s-m.served, 2), 'served_s': round(m.served, 2), 'known': m.known, 'i': m.i, 'at': place(*self.spot()[:2]), 'pct': round(self.pct, 1), **shut}); m.finished = True; self.warn(t)

    def warn(self, t):
        x, y, w = self.spot(); r = CFG['robot']['radius']; old = self.hazards.get('BOT-'+self.k); self.stands = x, y, w
        self.report({'id': 'BOT-'+self.k, 'version': (old['version'] if old else 0)+1, 'state': 'active', 'kind': 'robot', 'box': [round(v, 3) for v in (x-r, y-r, x+r, y+r)], 'pose': (x, y, w), 'place': place(x, y), 'source': 'the robot itself', 'confidence': 1.0, 'cause': self.cause, **({'fault': self.fault} if self.fault else {})}, t)

    def clear(self, why, t):
        old = self.hazards.get('BOT-'+self.k); self.report({**old, 'version': old['version']+1, 'state': 'cleared', 'why': why}, t)

    def lie(self, t):
        """While it cannot drive: once it stands still, correct the place it has announced and ask to be fetched."""
        m = self.m
        if t < self.down+2.5 or m.partner or self.req:
            return
        if self.rounds >= REPAIR['rounds']:
            why = f'fetched and repaired {self.rounds} times without getting home once: a person has to'; self.say('ABANDONED', why=why, needs='PERSON', pose=self.spot(), reasons={}); return self.fail(why)
        if math.dist(self.spot()[:2], self.stands[:2]) > .04:
            return self.warn(t)
        if not self.again and not getattr(self, 'called', False) or self.again and t >= self.again[0]:
            self.called = True; x, y, w = self.spot(); n = self.again[1] if self.again else 1
            self.ask('recovery', t, n, task='REC-'+self.k+f'-{self.count+1}', version=1, station='REPAIR', spot=('TOW', x, y, w)+('stalled',)*self.cause.startswith('stalled'), hazard='BOT-'+self.k, needs='tow', service_s=0.0, place=place(x, y), pct=round(self.pct, 1), why=self.cause, **({'avoid': sorted(self.shun)} if self.shun else {})); self.shun = set()

    def peer_in_front(self, m, t):
        """The tower stands ready: let go of the wheels."""
        if self.state == 'DISABLED' and self.m.partner == m['from']:
            self.neutral(True); self.mail.post(t, m['from'], 'WHEELS_FREE', m['corr'], pose=self.spot())

    def peer_wheels_free(self, m, t):
        if self.m and self.m.other == m['from'] and self.m.done == 0:
            self.hitch('couple '+m['from'])

    def on_hitch(self, h, t):
        """What this robot's own drawbar reports."""
        m = self.m
        if not m or m.kind != 'recovery':
            return
        if h['state'] == 'coupled' and not m.towing and m.done == 0:
            m.towing = True; m.done = 1; self.state = 'TOWING'; self.say('COUPLED', other=m.other, task=m.task, why=h['why'], distance_m=h['distance_m']); self.mail.post(t, m.other, 'COUPLED', m.task)
        elif h['state'] == 'refused' and m.done == 0:
            m.tries += 1; self.say('HITCH REFUSED', other=m.other, task=m.task, why=h['why'])
            if m.tries >= TOW['tries']:
                self.neutral(False); m.done = 2; self.give_up('could not couple: '+h['why'], t)
            else:
                self.hitch('couple '+m.other)
        elif h['state'] == 'broken' and m.towing:
            m.towing = False; m.done = 2; self.brake(); self.say('TOW BROKE', other=m.other, task=m.task, version=m.version, why=h['why'], force_N=h['force_N']); self.mail.post(t, m.other, 'TOW_BROKE', m.task); m.cancelled = True; self.state = 'RETURNING'; m.end = None
        elif h['state'] == 'open' and m.towing:
            m.towing = False; m.done = 2; m.finished = True; self.state = 'RETURNING'; self.say('DROPPED', other=m.other, task=m.task, version=m.version); self.mail.post(t, m.other, 'RELEASED', m.task)

    def peer_coupled(self, m, t):
        if self.state == 'DISABLED':
            self.state = 'TOWED'; self.clear('in tow, the tower holds the floor for both', t)

    def peer_tow_broke(self, m, t):
        self.neutral(False); self.brake(); self.state, self.down = 'DISABLED', t; self.cause = 'the drawbar opened on the way'; self.called = False; self.m.partner = None; self.warn(t)

    def peer_released(self, m, t):
        """On the pad of the repair bay."""
        if self.state != 'TOWED':
            return
        self.neutral(False); self.n += 1; self.rounds += 1; r = self.around(lambda c: route(self.bay, 'REPAIR', c)) or route(self.bay, 'REPAIR', ()); self.m = Mission(self.n, 'reentry', {'task': m['corr']}, r, t); self.state, self.down, self.called = 'REPAIR', t, False
        old = self.hazards['BOT-'+self.k]; self.report({**old, 'version': old['version']+1, 'state': 'active', 'place': 'REPAIR', 'box': [round(v, 3) for v in (PAD[0]-.283, PAD[1]-.283, PAD[0]+.283, PAD[1]+.283)], 'why': 'in the repair bay'}, t); self.say('REPAIR', dwell_s=REPAIR['dwell_s'], pct=round(self.pct, 1), note='simulated repair: the robot waits'); self.send({'type': 'reentry', 'n': self.n, 'key': r.key})

    def check(self, t):
        """Health check over the first metres it drives by itself again."""
        m = self.m; gone = m.i*STEP
        if m.off > REPAIR['check_error_m']:
            self.say('CHECK FAILED', off_path_m=round(m.off, 3)); self.disable('failed its health check', t); return
        if gone >= REPAIR['check_m']:
            self.say('HEALTHY', driven_m=round(gone, 2), off_path_m=round(m.off, 3), seconds=round(t-self.down, 1), pct=round(self.pct, 1)); self.clear('repaired and checked', t); self.state = 'RETURNING'

    # --- driving, ten times a second
    def fail(self, cause, everybody=False):
        self.state, self.cause = 'FAULT', cause; self.fork and self.fork(None); self.brake(); self.send({'type': 'failed', 'cause': cause, 'everybody': everybody, 'task': self.m.task if self.m and not self.m.finished else None})

    def tick(self, t):
        dt, self.t = t-(self.t if self.t is not None else t), t; self.start = t if self.start is None else self.start
        if self.state == 'FAULT':
            return
        m = self.m; self.mail.tick(t); self.sense(t); self.busy = self.busy if self.state in ('IDLE', 'BIDDING', 'OFFERED') else t
        if m and m.shelter is not None and m.r.station_id == 'REPAIR' and self.real_pct < B['charge_to_pct'] and self.state != 'FAULT':      # sheltering in the repair bay: its charger works for everybody
            self.real_kJ = min(B['capacity_kJ'], self.real_kJ+B['charge_pct_per_s']/100*B['capacity_kJ']*dt); self.kJ = self.kJ if self.load.blind else self.real_kJ
        if self.state in ('CHARGING', 'REPAIR') and self.real_pct < B['charge_to_pct'] and not (self.state == 'REPAIR' and self.enough()):
            self.real_kJ = min(B['capacity_kJ'], self.real_kJ+B['charge_pct_per_s']/100*B['capacity_kJ']*dt); self.kJ = self.kJ if self.load.blind else self.real_kJ
        elif self.state == 'CHARGING' and not self.load.blind:                   # without a reading it cannot know that it is full, so it stays
            self.state, self.low = 'IDLE', False; self.say('CHARGED', bay=self.bay, pct=round(self.pct, 1))
        elif self.state == 'REPAIR' and t > self.down+REPAIR['dwell_s']:
            self.state = 'CHECK'; self.down = t; self.say('CHECK', what=f"drives {REPAIR['check_m']} m by itself", pct=round(self.pct, 1))
        elif self.state == 'BIDDING' and t > self.bid['expires']+1:              # nobody ever told how this auction ended
            self.state, self.bid = 'IDLE', None
        elif self.state == 'OFFERED' and t > self.offer['until']:
            self.state, self.offer = self.offer['was'], None
        elif self.state == 'IDLE' and (self.low or self.pct < E['ready_pct']) and self.pct < B['charge_to_pct'] and t-self.asked > 2:      # a full robot gains nothing on the charger
            self.asked = t; self.send({'type': 'charge', 'bay': self.bay})
        if self.req:
            self.auction(t)
        if self.cargo and not (m and m.hand) and self.guard(t) and self.state == 'FAULT':
            return
        if self.state == 'DISABLED':
            return self.lie(t)
        if not m or self.state in ('TOWED', 'REPAIR', 'FAULT') or self.m is not m:      # FAULT: given up just now, because nobody can fetch it
            return
        if self.state == 'RESERVED' and m.end is None and self.load.lost:        # still in its bay: does not set off
            self.say('ABORTED', task=m.task, version=m.version, why='no reading from its battery'); self.state, self.m = 'IDLE', None; return
        r = m.r
        if m.result is not None:                                                 # the running drive goal ended
            ok, m.result, m.busy = m.result, None, False
            if ok:
                m.i, m.tries = m.end, 0
                if m.i == r.last:
                    if self.state == 'CHECK':
                        self.check(t)
                    self.state, self.m = 'IDLE', None; self.low = False; self.rounds = 0; self.say('HOME', bay=self.bay, task=m.task, kind=m.kind, pct=round(self.pct, 1), waited_s=round(m.waited, 1), **({'real_pct': round(self.real_pct, 1)} if self.load.blind else {})); return self.study(m, t)
                if m.stop and m.i == m.stop[0]:
                    self.arrive(m, t)
            else:
                m.tries += 1; m.end = None; self.say('RETRY', task=m.task)
                if m.tries > 3:
                    return self.disable(f'controller gave up {m.tries} times', t)
        if m.shelter is not None:
            if self.empty or self.pct <= E['stop_pct']+self.extra_W*.005:        # nothing more to hope for; it stands off the lanes
                return self.disable('battery at the reserve: stays in its shelter', t)
            self.sheltered(t)
            if m.shelter is not None:
                return
        if m.hand or m.at is not None and not m.left and m.kind != 'recovery':   # a handling comes to its end, whatever happens to its task meanwhile
            self.work(t, dt); m = self.m
            if self.state == 'FAULT':
                return
        if not m.hand and self.broken(t):                                        # drives that are not used cannot be found to have failed; first the fork has to come in
            return
        if self.state == 'CHECK':
            self.check(t)
            if self.state == 'DISABLED':
                return
        if self.again and t >= self.again[0] and not self.req and not m.finished and m.kind in ('task', 'handover'):
            _, n, kind = self.again; self.again = None
            if kind == 'handover':
                self.hand_over(self.why, t, n)
            elif not m.frozen and not m.partner:
                self.seek(t, n)
        if m.kind in ('task', 'handover') and m.joint_s and self.state == 'BUSY' and not m.partner and m.asked is None and not self.req and not m.finished and not m.cancelled:
            m.asked = ''; self.seek(t, 1)
        if m.end is not None and t >= self.due['look'] and m.i < r.last:
            self.due['look'] = t+1.0; self.look_ahead(t); self.watch(m, t)
        if t >= self.due['heed'] and (self.hazards or self.net['wrecks']) and not getattr(m,'yielding',False):
            self.due['heed'] = t+.5; self.heed(t)
        if self.m is not m:
            return
        if m.frozen and not m.finished and not self.req and not self.again and m.parked and t >= self.due['park']:
            self.park(m.parked, t)
        if self.want and t >= self.due['route'] and m.end is not None and not getattr(m,'yielding',False):
            self.another_way(t)
        if m.end is not None and not m.hand and (self.empty or self.pct <= E['stop_pct']+self.extra_W*.005 and m.i < r.last-round(.3/STEP)):      # a robot that loses more than it should needs a little more to come to rest above the reserve
            return self.disable('battery empty: stops here' if self.empty else 'battery at the reserve: stops here', t)
        self.move(m, t)

    def seek(self, t, n):
        m = self.m; self.ask('assist', t, n, task=f'{m.task}+H{self.count+1}', version=1, station=m.pair, needs=m.needs, service_s=0.0, joint_s=m.joint_s, host=self.k, why=f'{self.k} cannot {m.needs}')

    def arrive(self, m, t):
        what = m.stop[1]; m.at = t
        if what == 'shelter':
            m.shelter = t; self.state = 'RETURNING'; self.want = None; self.short = 0; self.say('SHELTER', place=m.r.station_id, task=m.task, pct=round(self.pct, 1), why='charges here' if m.r.station_id == 'REPAIR' else 'waits off the lanes'); return
        if what in ('serve', 'place'):
            real = self.site['work'].get(m.task) if not m.known else None; m.cancelled |= m.finished; self.say('ARRIVED', station=m.station, task=m.task, version=m.version, service_s=0 if m.cancelled else round(m.service_s-m.served, 1))
            if real and not m.cancelled:
                self.say('LONGER', task=m.task, version=m.version, planned_s=m.service_s, needed_s=real, note='the station needs more work than announced (simulated)'); m.service_s = float(real)
            m.known = m.known or not m.cancelled                                 # whoever takes over from here on gets the real rest
            if m.kind == 'assist' and not m.cancelled:
                self.mail.post(t, m.other, 'IN_PLACE', m.task, life=60, pose=self.spot())
        elif what == 'hitch':
            self.say('IN FRONT', other=m.other, task=m.task, pose=self.spot()); m.tries = 0; self.mail.post(t, m.other, 'IN_FRONT', m.task, life=20, pose=self.spot())
        else:
            self.hitch('release')

    def move(self, m, t):
        r = m.r
        if m.hand or not self.stowed:                                            # never with the fork out
            if m.busy and self.fork and not self.stowed:
                self.brake(); self.say('ABANDONED', why='the fork is not in, or does not answer: a person has to', needs='PERSON', pose=self.spot(), reasons={}); self.fail('the fork is not in, or does not answer: a person has to')
            return
        if self.empty or self.state in ('FAULT', 'DISABLED', 'TOWED', 'REPAIR'):      # the only place that gives drive orders: an empty battery moves nothing, a broken robot does not drive
            return
        if not m.busy or m.i > m.moved[1] or m.sec == r.dock:                    # a docking has its own time limits (config/docking.yaml)
            m.moved = (t, m.i)
        elif t-m.moved[0] > RULE['stall_s']:
            return self.disable(f"stalled: free to drive for {RULE['stall_s']} s but not moving", t)
        first, last, _ = r.sec[m.sec]; m.end = m.end if m.end is None or m.end <= last else last
        if m.who and not m.busy and not m.wait:
            m.wait = t; self.say('WAIT', at=place(*map(float, r.xy[m.i])), needs=m.where, held_by=m.who, task=m.task)
        elif m.wait and not m.who:
            m.waited += t-m.wait; self.say('GO', waited_s=round(t-m.wait, 1), task=m.task); m.wait = None
        if not m.busy and (m.i == last or m.sec == r.dock and m.left) and m.auth > last:      # second case: a docking that did not get to the pad. It backs out from where it stands
            short = m.i < last; m.sec += 1; m.i, m.end = r.sec[m.sec][0], None; m.i = self.nearest() if short else m.i; first, last, _ = r.sec[m.sec]
        end = min(last, m.auth) if m.cap is None else min(last, m.auth, m.cap)
        # A reverse grant may arrive after ownership has been released. Wait
        # on the currently reserved spur; never restart the abandoned dock.
        if m.sec == r.dock and (end < last or m.left or m.cancelled or m.finished or m.at is not None):      # a docking needs the floor all the way to the pad and something to do there
            if m.busy:
                self.brake()                                                     # the answer comes through on_dock()
            elif not m.left and (m.cancelled or m.finished):
                m.at = m.at or t                                                 # turns round here, see work()
            return
        if end > max(m.i, m.end or 0) and self.state != 'RESERVED' and not m.towing and not self.clears(m, end):      # it would have to stop somewhere on the next piece, perhaps in a gate or crossing. A piece always ends where stopping is allowed
            if not m.busy:
                self.disable(f'battery does not last to clear {self.next_crossing(m, end)}: stops before it', t)
            return
        if end > m.i and (m.end is None or end > m.end or end < m.end and m.busy):
            if self.state == 'RESERVED':
                self.state = 'BUSY'; self.say('START', task=m.task, station=m.station, kind=m.kind, version=m.version, key=m.r.key)
            m.end, m.busy = end, True; self.drive(m, end)

    def nearest(self):
        """The sample of this section where the robot really stands. While it docks its number stays at the start of the straight, so that all the floor it may back up over stays reserved."""
        m = self.m; a, b, _ = m.r.sec[m.sec]; return a+int(np.hypot(*(m.r.xy[a:b+1]-self.spot()[:2]).T).argmin())

    def on_dock(self, h, t):
        """The end of a docking. h: ok, why, and the supervisor's own figures. A failed docking is not a broken robot: it stands still, tries again, then gives the task back and backs out."""
        m = self.m
        if not m or not m.busy or m.sec != m.r.dock or self.state in ('FAULT', 'DISABLED', 'TOWED'):
            return
        more = {k: v for k, v in h.items() if k not in ('ok', 'why')}
        stopped = m.cap is not None or m.left or m.cancelled or m.finished
        if h['ok'] and not stopped:
            m.fit = h.get('error_m', 0.0), h.get('error_deg', 0.0); m.result = True; self.say('DOCKED', task=m.task, version=m.version, station=m.station, attempt=m.docks+1, **more); return
        # A success delivered during cancellation/release cannot authorize work.
        # Keep the dock's prefix reserved and back out from the measured position.
        m.busy = False; m.end = m.i; m.docks += not stopped
        why = 'dock result arrived after a fleet stop or task release' if stopped and h['ok'] else h['why']
        self.say('DOCK STOPPED' if stopped else 'DOCK FAILED', task=m.task, version=m.version, station=m.station, attempt=m.docks, why=why, **more)
        if stopped or m.docks < DOCK['tries']:                                   # move() goes on from here
            return
        m.at = t                                                                 # no more tries; from now on like a robot that stands at the station and cannot work
        if not m.frozen:                                                         # frozen: somebody else is being looked for already
            m.frozen = True; why = f"docking failed {m.docks} times, last: {h['why']}"; self.call_off(why, t); self.say('CANNOT', task=m.task, why=why, pct=round(self.pct, 1), served_s=round(m.served, 1), left_s=round(m.service_s-m.served, 1)); self.park(why, t, 'dock')

    def clears(self, m, end):
        """Is there enough battery for the next piece? And if not for the one after it: better stop here, if a tower can get here but not there (right in front of a crossing it has no room)."""
        low = E['stop_pct']+self.extra_W*.005; then = next((h for h in m.r.holds if h > end), None); at = m.end if m.end is not None else m.i; fetch = lambda i: not refusal(self.bay, ('TOW', *map(float, m.r.xy[i].round(3)), round(float(m.r.yaw[i]), 3)))
        return self.reach(m.r, end, 0.0) >= low and not (then and self.reach(m.r, then, 0.0) < low and fetch(at) and not fetch(end))

    def next_crossing(self, m, end):
        """Name of the first gate or junction on the next piece, for the log."""
        names = [place(*map(float, m.r.xy[i])) for i in range(m.i, end+1, 4)]; return next((n for n in names if n.startswith(('GATE', 'J-'))), names[-1])

    # --- figures for fitting the waiting model (training runs only)
    def watch(self, m, t):
        if self.site['study'] and t-(m.study[-1][0] if m.study else -99) > 8:
            f = MEASURED[self.law]['time']; m.study.append((t, m.waited+(t-m.wait if m.wait else 0), inputs(m.r, [o for o in self.net['traffic'] if o['robot'] != self.k], self.to_do(), f, m.i, m.left)))

    def study(self, m, t):
        if self.site['study']:
            self.fits[m.n] = [(x, m.waited-w) for _, w, x in m.study]

    def report_state(self):
        """Sign of life and progress, ten times a second."""
        m = self.m; q = {'type': 'state', 'at': self.t, 'state': self.state, 'pct': round(self.pct, 2), 'real_pct': round(self.real_pct, 2), 'extra_W': round(self.extra_W, 1), 'held_W': round(self.load.held, 1), 'guard_kJ': round(self.load.guard_kJ, 2), 'meter': not self.load.blind, 'task': m.task if m and not m.finished else None, 'mission': m.n if m else None, 'i': 0, 'left': False}
        return q if not m else {**q, 'rev': m.rev, 'i': m.i, 'done': m.done, 'left': m.left, 'busy': m.busy, 'cap': m.cap, 'slack': self.slack, 'served': round(m.served, 2), 'version': m.version, **({'stranded_returner': True} if self.stranded_returner(self.t) else {})}


# ---------------------------------------------------------------- the hub

class Hub:
    """send(message) to all robots, say(event, robot, **details) into the log. policy: 'cost' = lowest total, 'nearest' = shortest way to the station."""

    def __init__(self, names, tasks, policy, send, say, closed=(), clear=(), loads=None):
        self.book = Book(loads or {}); self.sight = {}                           # Phase 8: where every load is; what the rails of every place report: (left, right, when)
        assert policy in ('cost', 'nearest'); self.send, self.say, self.policy = send, say, policy; self.closed = set(closed); self.t0 = None; self.open = None; self.count = 0; self.halted = False; self.ledger, self.offers = {}, {}; self.hazards = Hazards(); self.clear = sorted(clear, key=lambda c: c['at']); self.shared = -9.0; self.final, self.shut = {}, set(); self.kept = {}; self.over = {}; self.turn = None; self.isolation_request = self.isolation_observe = None; self.isolation_pending = {}      # over: robot -> (since when passed over, last time, route it wanted); turn: (robot, until) whose way out is kept free.   since when a robot is out for good; hazards that were active a moment ago; robot -> (task, owner, until): kept free as the second robot of a joint job
        self.tasks = {q['id']: {**q, 'state': 'PLANNED', 'robot': None, 'rounds': 0, 'blocked': 0, 'lost': 0, 'retry': 0.0, 'version': 0, 'left_s': q['service_s'], 'work': [], 'known': False, 'joint_left': q['joint_s'], 'role': 'task', 'held': False} for q in tasks}; assert len(self.tasks) == len(tasks), 'task numbers must be unique'
        self.bots = {k: {'state': None, 'pct': None, 'heard': None, 'task': None, 'n': None, 'rev': 0, 'i': 0, 'done': 0, 'left': False, 'wait': None, 'slack': None, 'cap': None, 'served': 0.0, 'told': 0.0, 'since': 0.0, 'blocked': None, 'code': None, 'by': [], 'at': 0.0, 'no': 0, 'down': 0} for k in names}; self.floor = Traffic({k: Parked(self.bay(k)) for k in names}, SEP)
        self.bays = {self.bay(k): {'robot': k, 'use': 'home'} for k in names}    # every robot owns one bay: reserved while it is out, so nobody ever comes home to a taken charger

    bay = staticmethod(lambda k: CFG['robots'][k]['bay'])
    joint = staticmethod(lambda q: bool(q['pair'] and q['joint_left']))          # a second robot is needed for what is left of it

    def start(self, t):
        self.t0 = t
        if self.book.at:
            self.say('LOADS', at=dict(self.book.at))
        for b in self.bots.values():
            b['heard'] = t

    # --- messages from the robots
    def hear(self, m, t):
        k = m['robot']; b = self.bots[k]
        if b['state'] == 'FAULT':
            if m['type'] == 'event' and m['event'] in ('ABANDONED',):
                self.on_event(k, b, m, t)
            elif m['type'] != 'state' or m['state'] != 'FAULT':
                self.send({'type': 'out', 'robot': k})                           # it was given up, but it is still alive: it has to stay out
            return
        b['heard'] = t; getattr(self, 'on_'+m['type'])(k, b, m, t)

    def on_state(self, k, b, m, t):
        if m['state'] == 'FAULT':
            return self.fault(k, 'reports a fault', t)
        if m.get('at') is not None and m['at'] < b['at']:                        # an old copy
            return
        b['at'] = m.get('at') or 0.0
        was, b['state'], b['pct'] = b['state'], m['state'], m['pct']; a = self.open
        if m['mission'] is not None and m['mission'] == b['n']:
            b['slack'], b['served'], b['cap'] = m['slack'], m['served'], m['cap'] if m['rev'] == b['rev'] else None; b['stranded_returner'] = m.get('stranded_returner') is True and m['rev'] == b['rev']; b['busy'] = m['busy']
            if m['rev'] == b['rev'] or m['i'] <= self.floor.auth[k]:
                b['blocked'] = None if m['i'] > b['i'] and m['i'] != self.floor.r[k].shelter else b['blocked']; b['i'], b['done'] = m['i'], m['done']; b['left'] = m['left'] if m['rev'] == b['rev'] else b['left']
            if b['cap'] is not None and b['cap'] < self.floor.auth[k]:
                self.floor.shorten(k, b['cap'])                                  # the robot has promised to stop there
        elif m['state'] == 'RESERVED' and m['task'] != b['task']:
            self.send({'type': 'release', 'robot': k, 'task': m['task'], 'version': m['version']})
        elif m['state'] == 'RESERVED' and b['n'] is None and a and a['winner'] == k:      # its confirmation got lost
            self.on_accept(k, b, {'auction': a['id'], 'task': m['task'], 'version': m['version'], 'mission': m['mission']}, t)
        use = {'CHARGING': 'charging', 'IDLE': 'home', 'BIDDING': 'home', 'OFFERED': 'home', 'RESERVED': 'home'}.get(m['state'], 'reserved'); bay = self.bays[self.bay(k)]
        if use != bay['use']:
            bay['use'] = use; self.say('BAY', k, bay=self.bay(k), use=use)
        if m['state'] == 'IDLE' and was not in (None, 'IDLE', 'BIDDING', 'OFFERED'):      # somebody is free again: offer the waiting tasks at once
            for q in self.tasks.values():
                q['retry'] = min(q['retry'], t)

    def on_bid(self, k, b, m, t):
        a = self.open
        if not a or m['auction'] != a['id'] or a['phase'] != 'bids' or t > a['closes']:
            return self.say('LATE', k, auction=m['auction'], task=m['task'], total=m['total'], why='the auction is closed')
        if k in a['bids'] or k in a['passes']:
            return self.say('REPEATED', k, auction=m['auction'], task=m['task'])
        a['help'][k] = m.get('help'); a['bids'][k] = m; self.say('BID', k, **{x: m[x] for x in ('auction', 'task', 'total', 'parts', 'raw', 'distance_m', 'eta_s', 'expires', 'help') if x in m})

    def on_pass(self, k, b, m, t):
        a = self.open
        if a and m['auction'] == a['id'] and a['phase'] == 'bids' and k not in a['bids'] and k not in a['passes']:
            a['help'][k] = m.get('help'); a['passes'][k] = m['code'], m['reason']; self.say('PASS', k, auction=m['auction'], task=m['task'], code=m['code'], reason=m['reason'], **{x: m[x] for x in ('raw', 'help') if m.get(x)})

    def on_accept(self, k, b, m, t):
        a, o = self.open, self.offers.get(m['auction'])
        if a and a['phase'] == 'award' and a['id'] == m['auction'] and a['winner'] == k:
            b['n'], a['task']['state'] = m['mission'], 'ASSIGNED'; self.say('ACCEPT', k, auction=a['id'], task=m['task'], version=m['version'], after_s=round(t-a['opened'], 2)); self.send({'type': 'closed', 'auction': a['id'], 'winner': k}); self.open = None
        elif o and o['to'] == k and self.tasks[m['task']]['version'] == m['version'] and b['task'] == m['task']:
            if b['n'] is None:
                b['n'] = m['mission']; self.tasks[m['task']]['state'] = 'ASSIGNED'; self.say('ACCEPT', k, auction=m['auction'], type=o['kind'], task=m['task'], version=m['version'], left_s=o['message']['left_s'])
            o['done'] = True
        elif b['task'] != m['task']:
            self.say('LATE', k, auction=m['auction'], task=m['task'], why='confirmed too late'); self.send({'type': 'release', 'robot': k, 'task': m['task'], 'version': m['version']})

    def on_refuse(self, k, b, m, t):
        a, o = self.open, self.offers.get(m['auction'])
        if a and a['phase'] == 'award' and a['id'] == m['auction'] and a['winner'] == k:
            self.withdraw(m['reason']); self.decide(t)
        elif o and o['to'] == k and not o['done']:
            self.undo(o, m['reason'], t)

    def on_cancelled(self, k, b, m, t):
        q = self.tasks[m['task']]
        if q['cancel'] is not None and 'ask' in q and q['robot'] == k:
            self.cancel(q, t, True)

    def on_charge(self, k, b, m, t):
        bay = self.bays[m['bay']]
        if bay['robot'] == k and b['task'] is None and not (self.open and k in self.open['bids']):
            self.send({'type': 'bay', 'robot': k})

    def on_failed(self, k, b, m, t):
        self.stop_all(k, m['cause'], t) if m['everybody'] else self.fault(k, m['cause'], t)

    def on_hazard(self, k, b, m, t):
        h = m['hazard']
        if self.hazards.merge(h):
            self.say('HAZARD', k, **{x: h.get(x) for x in ('id', 'version', 'state', 'kind', 'place', 'box', 'source', 'confidence', 'seen_from_m', 'cause', 'why', 'expires') if h.get(x) is not None})

    def reopen(self, gone, t, code=None):
        """Something that was in the way is gone: tasks that nobody could reach get another chance, and whoever waits for a way out may look again. code: only tasks closed for this reason."""
        for b in self.bots.values() if code is None else ():
            b['blocked'] = None
        for q in self.tasks.values():
            if q['state'] == 'UNREACHABLE' and (code is None or q.get('poor')):
                q.update(state='QUEUED', blocked=0, futile=0, poor=None, lack=None, retry=t, held=False); self.say('REOPENED', task=q['id'], station=q['station'], why=f"{', '.join(sorted(gone))} gone")

    def on_event(self, k, b, m, t):
        if m['no'] <= b['no']:                                                   # an old copy: every entry counts once
            return
        b['no'] = m['no']; e, m = m['event'], m['data']; q = self.tasks.get(m.get('task')); mine = q and q['robot'] == k and q['state'] not in FINAL and m.get('version', q['version']) == q['version']; self.say(e, m.get('who', k), **{x: v for x, v in m.items() if x != 'who'})
        if e == 'BLOCKED':
            b.update(blocked=b['blocked'] if b['blocked'] and b['code'] == m['code'] else t, code=m['code'], by=m['by'])
        elif e == 'FREE AGAIN':
            b['blocked'] = None
        elif e == 'LOAD GONE':
            self.reopen([f'extra load of {k}'], t, 'BATTERY')
        if e == 'START' and mine:
            q['state'] = 'UNDER WAY'
        elif e == 'ARRIVED' and mine:
            q['state'] = 'IN SERVICE'
        elif e == 'LONGER' and mine:
            q.update(service_s=m['needed_s'], left_s=m['needed_s'], known=True)
        elif e in ('LOADED', 'PLACED', 'LOAD LOST'):
            self.moved(e, k, b, m, q, mine, t)
        elif e == 'SERVED' and mine:
            self.settle(q, k, m['served_s'], t)
        elif e in ('GIVES UP', 'CALLED OFF', 'TOW BROKE') and mine:
            q['state'] = 'CANCELLED' if e == 'CALLED OFF' else 'FAILED'; b['task'] = None; self.say(q['state'], k, task=q['id'], why=m['why'])
            if e == 'TOW BROKE':
                self.uncouple(k, m['other'], None)
        elif e == 'COUPLED' and mine:
            v = m['other']; q['state'] = 'UNDER WAY'; self.floor.broken.discard(v); self.floor.gone.add(v); self.floor.trailer[k] = TRAIL; self.bots[v].update(n=None, task=None)
        elif e == 'DROPPED' and mine:
            q.update(state='DONE', done=t); b['task'] = None; self.say('DONE', k, task=q['id'], station='REPAIR', late=False, took_s=round(t-self.t0-q['at'], 1)); self.uncouple(k, m['other'], route(self.bay(m['other']), 'REPAIR', ()))
        elif e in ('HOME', 'ABORTED'):
            self.home(k, b)
            if e == 'ABORTED' and mine:
                self.drop(q, m.get('why', 'given back'), t)

    # --- Phase 8: loads
    def see(self, place, left, right, t):
        """What the rails of a place report, straight from the place."""
        self.sight[place] = left, right, t

    def there(self, place, t):
        """Do both rails of this place report a load right now?"""
        s = self.sight.get(place); return bool(s and s[0] and s[1] and t-s[2] <= CHECK['silent_s'])

    def moved(self, e, k, b, m, q, mine, t):
        """A robot says that it has taken, set down or lost a load. The books follow only if the message fits them; a task is not done before the rails of its place agree."""
        p = m['load']
        if e == 'LOAD LOST':
            self.book.lose(p)
            for o in self.tasks.values():
                if o.get('load') == p and o['state'] not in FINAL and (o['robot'] == k or o['phase'] == 'bring'):
                    self.spoil(o, 'LOAD LOST', m['why'])
            return
        why = (self.book.take if e == 'LOADED' else self.book.put)(p, k, m['at'], m['token'])
        if why:
            self.say('LOAD REFUSED', k, task=m['task'], load=p, at=m['at'], what=e, why=why)
            if mine:
                self.spoil(q, 'BOOKS', why)
        elif e == 'LOADED' and q and q['state'] not in FINAL:                    # also if the robot has given the task back while its fork was at work
            q.update(station=q['to'], phase='bring', left_s=PAY['plan_s']); q['work'].append([k, m['seconds']]); q['cancel'] = t-self.t0+q.pop('cancel_loaded') if 'cancel_loaded' in q else q['cancel']      # test: the customer changes their mind while the load is on its way
        elif e == 'LOADED' and q:                                                # the task was cancelled while the fork was at work
            self.give_back(q, k, t)
        elif q and q['state'] not in FINAL:
            q['check'] = t+CHECK['confirm_s'], k, m['seconds']
        elif (n := self.tasks.get('RET-'+m['task'])) and n['robot'] is None and n['state'] not in FINAL:      # cancelled while it was being set down: has to be taken from there again
            n.update(station=m['at'], phase='take', left_s=2*PAY['plan_s'])

    def spoil(self, q, code, why):
        """A task with a load that no robot can finish any more."""
        k, v = q['robot'], q['version']; q.pop('check', None)
        if self.open and self.open['task'] is q:
            self.send({'type': 'closed', 'auction': self.open['id'], 'winner': None}); self.open = None
        if k:                                                                    # the robot is told as after on_park, and asks again until it has heard it
            b = self.bots[k]; b['task'] = None; self.own(q, None, why); x = {'type': 'owner', 'corr': f"{k}-P{b['n']}", 'kind': 'handover', 'task': q['id'], 'version': q['version'], 'from': k, 'to': None, 'left_s': q['left_s']}; self.ledger[x['corr'], q['id'], v] = x; self.send(x)
        q['state'] = 'FAILED'; self.say('FAILED', task=q['id'], code=code, load=q['load'], why=why)

    def confirm(self, t):
        for q in list(self.tasks.values()):
            if 'check' in q and q['state'] not in FINAL:
                until, k, seconds = q['check']
                if self.there(q['to'], t):
                    del q['check']; self.settle(q, k, seconds, t, rails=True)
                elif t > until:
                    self.book.lose(q['load']); self.say('LOAD LOST', k, load=q['load'], task=q['id'], place=q['to'], why='the robot has set it down, the rails do not confirm it', needs='PERSON'); self.spoil(q, 'NOT CONFIRMED', f"the rails of {q['to']} report no load")

    def give_back(self, q, k, t):
        """A cancelled task whose load is on a robot already: it goes back to where it came from, as a task of its own."""
        name = 'RET-'+q['id']
        if name in self.tasks:
            return
        n = self.tasks[name] = {**{x: v for x, v in q.items() if x not in ('ask', 'check', 'jam', 'poor', 'shut', 'was_left', 'lack', 'cancel_loaded')}, 'id': name, 'station': q['from'], 'to': q['from'], 'phase': 'bring', 'at': round(t-self.t0, 1), 'due': None, 'cancel': None, 'state': 'QUEUED', 'robot': None, 'rounds': 0, 'blocked': 0, 'lost': 0, 'futile': 0, 'retry': t, 'version': 0, 'left_s': PAY['plan_s'], 'service_s': PAY['plan_s'], 'work': [], 'held': False}
        self.say('TASK', task=name, station=n['station'], kind=n['kind'], priority=n['priority'], due=None, service_s=n['service_s'], load=n['load'], to=n['to'], why=f"{q['id']} was cancelled with the load on {k}")

    def waits_for_load(self, q, t):
        """Not yet: the load of this task is not where it has to be taken, somebody else is busy with it, or something still stands on the rails it goes to."""
        if not q.get('load'):
            return False
        at = self.book.at.get(q['load']); others = [o for o in self.tasks.values() if o is not q and o.get('load') == q['load'] and o['state'] not in (*FINAL, 'UNREACHABLE')]
        ok = not any(o['robot'] for o in others) and (at in self.bots if q['phase'] == 'bring' else at == q['station']) and self.book.on(q['to']) is None
        if ok:
            q['lack'] = None; return False
        hope = any(o.get('load') and not o.get('lack') and o['state'] not in (*FINAL, 'UNREACHABLE') for o in self.tasks.values() if o is not q); q['lack'] = t if hope else q.get('lack') or t      # another load task that can still go on may change it
        if t-q['lack'] > RULE['wait_limit_s']:
            q['state'] = 'UNREACHABLE'; self.say('UNREACHABLE', task=q['id'], station=q['station'], code='NO LOAD', why=f"{q['load']} is at {at}, {q['to']} holds {self.book.on(q['to'])}, for {RULE['wait_limit_s']} s; tried again when a hazard is gone")
        return True

    def settle(self, q, k, seconds, t, **more):
        """The work is finished. Counts once, with the seconds of everybody who worked on it."""
        q['work'].append([k, seconds]); total = round(sum(s for _, s in q['work']), 2); q.update(state='DONE', done=t, left_s=0.0, joint_left=0.0); self.bots[k]['task'] = None
        self.say('DONE', k, task=q['id'], station=q['station'], late=bool(q['due'] and t-self.t0 > q['due']), took_s=round(t-self.t0-q['at'], 1), worked=q['work'], needed_s=q['service_s'] if q['role'] != 'assist' else q['joint_s'], total_s=total, **({'load': q['load'], **more} if q.get('load') else {}))

    def uncouple(self, k, v, r):
        """The towed robot stands on its own floor again: on the repair pad, or where the drawbar opened."""
        self.floor.trailer.pop(k, None); self.floor.gone.discard(v)
        if r is None:
            x, y = self.bots[v].get('pose', self.floor.r[k].xy[max(0, self.bots[k]['i']-14)])[:2]; self.floor._put(v, route(self.bay(v), None, (float(x), float(y), 0.0)), 0, 0); self.floor.broken.add(v)
        else:
            self.floor._put(v, r, 0, 0); self.floor.pair = {p for p in self.floor.pair if v not in p or k in p}      # if it was a tower itself, it is away now from the robot it had to leave behind
        self.bots[v].update(i=0, left=True, done=0, rev=0, cap=None, wait=None, n=None)

    def on_reentry(self, k, b, m, t):
        if m['n'] <= (b['n'] or 0) or m['n'] <= b['down']:
            return
        r = route(*keyed(m['key']))
        if self.floor.r[k].key != r.key or k in self.floor.gone:
            self.floor.gone.discard(k); self.floor.broken.discard(k); self.floor._put(k, r, 0, 0)
        b.update(n=m['n'], rev=0, i=0, done=0, left=True, cap=None, wait=None, task=None)

    def home(self, k, b):
        """The robot stands in its bay without a job: its route, its floor and its place in the books are free again."""
        b.update(task=None, n=None, rev=0, i=0, done=0, left=False, wait=None, slack=None, cap=None, served=0.0); self.floor.wide.discard(k); self.floor.pair = {p for p in self.floor.pair if k not in p}; done = self.floor.set(k, Parked(self.bay(k))); assert done

    # --- who owns what: every change makes a new version, and only the owner of the newest version can finish, hand over or give back
    def own(self, q, k, why, corr=None):
        was = q['robot']; q['robot'] = k; q['version'] += 1; self.say('OWNER', k or '', task=q['id'], version=q['version'], was=was, left_s=q['left_s'], why=why, **({'corr': corr} if corr else {}))

    def back(self, q, why, t, limit=True):
        """What is left of a task goes back into the list."""
        k = q['robot']; self.own(q, None, why); q.update(state='QUEUED', retry=t, held=False); self.say('REQUEUE', k or '', task=q['id'], version=q['version'], left_s=q['left_s'], why=why)

    def drop(self, q, why, t):
        """The owner does not go on with this job. A task goes back into the list; a job for another robot ends, and that robot is told."""
        if 'check' in q:                                                         # its part is done, now the rails decide
            return
        if q['role'] == 'task':
            return self.back(q, why, t)
        q['state'] = 'FAILED'; self.say('FAILED', q['robot'] or '', task=q['id'], why=why); self.send({'type': 'lost', 'to': q['by'], 'who': q['robot'], 'task': q['id']})

    def on_park(self, k, b, m, t):
        """A robot gives up a task and nobody could take it over directly."""
        q = self.tasks[m['task']]; key = m['corr'], m['task'], m['version']
        if key not in self.ledger:
            if q['robot'] != k or q['version'] != m['version'] or q['state'] in FINAL:
                return
            q['left_s'], q['known'] = m['left_s'], m.get('known', True); q['work'] += [[k, m['served_s']]]*(m['served_s'] > 0); b['task'] = None; self.back(q, f"{k}: {m['why']}", t); self.futile(q, m['why'], t, m.get('code')); self.ledger[key] = {'type': 'owner', 'corr': m['corr'], 'kind': 'handover', 'task': q['id'], 'version': q['version'], 'from': k, 'to': None, 'left_s': q['left_s']}
        self.send(self.ledger[key])

    def futile(self, q, why, t, code=None):
        """The same task has come back several times without any progress, or for want of a second robot: every time it waits twice as long, in the end it is closed until something has changed. Other tasks go on meanwhile."""
        q['futile'] = 0 if q.get('was_left') != q['left_s'] and code not in ('partner', 'dock', 'load') else q.get('futile', 0)+1; q['was_left'] = q['left_s']; q['retry'] = t+P['again_s']*2**q['futile']
        if q['futile'] >= A['give_up']:
            q['state'] = 'UNREACHABLE'; self.say('UNREACHABLE', task=q['id'], station=q['station'], left_s=q['left_s'], code={'partner': 'NO PARTNER', 'dock': 'DOCKING', 'load': 'HANDLING'}.get(code, 'NO PROGRESS'), why=f'{why}, {A["give_up"]} times; tried again when a hazard is gone')

    def in_the_way(self, r):
        """Where a tow on this route would first meet a robot that cannot drive on itself: the lane, for the next try."""
        f = self.floor; z = [int(z[0]) for j in f.stuck() if len(z := np.flatnonzero(near(r, f.r[j], SEP+WIDER)[0][:, f.tail[j]//S:f.auth[j]//S+1].any(1)))]; return movement(r, min(z)*S) if z else None

    def on_commit(self, k, b, m, t):
        """Change of owner agreed between two robots: all of it or nothing. Task, version, new owner, route and floor are checked and changed in one step; the same request twice gets the same answer."""
        key = m['corr'], m['try']; to = m['to']; o = self.bots[to]
        if key in self.ledger:
            return self.send(self.ledger[key])
        q = self.tasks.get(m['task']); r = route(*keyed(m['key'])); new = q is None and m['kind'] in ('assist', 'recovery') and m['version'] == 1
        why = 'unknown task' if not q and not new else f"outdated: version {m['version']} of {q['id']}, the hub has {q['version']}, owner {q['robot']}" if q and (q['version'] != m['version'] or q['robot'] != k or q['state'] in FINAL) else f"{q['id']} is being cancelled" if q and 'ask' in q else \
            f'{to} is no longer free' if o['task'] or o['n'] is not None or o['state'] not in ('IDLE', 'OFFERED', 'CHARGING', 'BIDDING') or self.open and self.open['winner'] == to else 'no such route' if r is None else None
        if not why and new and m['kind'] == 'recovery' and (busy := next((j for j, x in self.bots.items() if j != k and x['state'] in ('TOWED', 'REPAIR', 'CHECK')), None) or next((x['by'] for x in self.tasks.values() if x['role'] == 'recovery' and x['state'] not in FINAL), None)):
            why = f'the repair bay is taken by {busy}: one after the other'      # two tows at once would meet in front of the bay, and neither could give way
        lane = None
        if not why:
            if m['kind'] == 'recovery':
                self.floor.pair.add(frozenset((k, to))); self.floor.wide.add(to)
            if not self.floor.set(to, r):
                why = 'its route could block others for good just now'; lane = self.in_the_way(r) if m['kind'] == 'recovery' else None
            elif who := self.floor.advance(to, 0):                               # as in the hub's own auctions: the first piece of floor together with the job, or neither
                self.floor.set(to, Parked(self.bay(to))); why = f'cannot leave its bay now, {who} is in the way'
            if why:
                self.floor.wide.discard(to); self.floor.pair.discard(frozenset((k, to)))
        if why:
            self.ledger[key] = {'type': 'refused', 'corr': m['corr'], 'try': m['try'], 'to': k, 'why': why, **({'avoid': lane} if lane else {})}; self.say('REFUSED', to, auction=m['corr'], type=m['kind'], task=m['task'], by=k, why=why, **({'avoid': lane} if lane else {})); return self.send(self.ledger[key])
        if new:
            q = self.tasks[m['task']] = {'id': m['task'], 'station': m['station'], 'kind': m['kind'], 'at': t-self.t0, 'priority': 9, 'due': None, 'service_s': 0.0, 'cancel': None, 'pair': None, 'needs': None, 'joint_s': m['joint_s'], 'state': 'ASSIGNED', 'robot': k, 'rounds': 1, 'blocked': 0, 'lost': 0, 'retry': 0.0, 'version': 1, 'left_s': 0.0, 'work': [], 'known': True, 'joint_left': m['joint_s'], 'role': m['kind'], 'by': k, 'held': False}
        elif m['kind'] == 'handover':
            q['left_s'], q['known'] = m['left_s'], m.get('known', True); q['work'] += [[k, m['served_s']]]*(m['served_s'] > 0); b['task'] = None
        self.kept.pop(to, None)
        if m['kind'] == 'assist':                                                # the second robot is found
            self.kept = {x: v for x, v in self.kept.items() if v[1] != k}
        self.own(q, to, m['kind'], m['corr']); q['state'] = 'AWARDED'; o.update(task=q['id'], n=None, rev=0, i=0, done=0, left=False, wait=None, cap=None, since=t)
        x = {'type': 'owner', 'corr': m['corr'], 'kind': m['kind'], 'task': q['id'], 'version': q['version'], 'from': k, 'to': to, 'left_s': q['left_s'], 'station': m['station'], 'key': m['key'], 'joint_s': m['joint_s'], 'pair': m['pair'], 'needs': q['needs'], 'known': q['known']}
        self.ledger[key] = x; self.offers[m['corr']] = {'to': to, 'by': k, 'kind': m['kind'], 'task': q['id'], 'message': x, 'again': t+.5, 'until': t+4*P['answer_s'], 'done': False}; self.send(x)

    def undo(self, o, why, t):
        """The new owner never confirmed."""
        q = self.tasks[o['task']]; o['done'] = True; self.say('WITHDRAWN', o['to'], auction=o['message']['corr'], type=o['kind'], task=q['id'], why=why); self.home(o['to'], self.bots[o['to']])
        self.drop(q, why, t)

    # --- ten times a second
    def tick(self, t):
        if self.halted:
            return
        for q in list(self.tasks.values()):
            if q['state'] == 'PLANNED' and t-self.t0 >= q['at']:
                q['state'] = 'QUEUED'; self.say('TASK', task=q['id'], station=q['station'], kind=q['kind'], priority=q['priority'], due=q['due'], service_s=q['service_s'], **({'pair': q['pair'], 'needs': q['needs'], 'joint_s': q['joint_s']} if q['pair'] else {}), **({'load': q['load'], 'to': q['to']} if q.get('load') else {}))
            if q['cancel'] is not None and t-self.t0 >= q['cancel'] and q['state'] != 'PLANNED' and q['state'] != 'AWARDED':      # just given to somebody: first it has to be clear who has it
                self.cancel(q, t)
        while self.clear and t-self.t0 >= self.clear[0]['at']:                   # a hazard is gone: somebody from maintenance reports it (simulated)
            c = self.clear.pop(0); old = self.hazards.get(c['id'])
            if old:
                h = {**old, 'version': old['version']+1, 'state': 'cleared', 'source': 'maintenance', 't': round(t, 2), 'by': 'hub'}; self.hazards.merge(h); self.shared = -9.0; self.say('HAZARD', **{x: h[x] for x in ('id', 'version', 'state', 'kind', 'place', 'source')})
        shut = {h['id'] for h in self.hazards.active(t)}
        if self.shut-shut:                                                       # cleared, or too old to be believed. A new hazard opens nothing
            self.reopen(self.shut-shut, t)
        self.shut = shut
        for k, b in self.bots.items():
            if b['state'] != 'FAULT' and t-b['heard'] > A['silent_s']:
                self.fault(k, f"no sign of life from its agent for {A['silent_s']} s", t)
        self.certify_isolated(t)
        for o in self.offers.values():
            if not o['done']:
                if t > o['until']:
                    self.undo(o, 'did not confirm', t)
                elif t > o['again']:
                    o['again'] = t+.5; self.send(o['message'])
        if t-self.shared >= 1:                                                   # once a second: what every robot needs for its forecasts
            self.shared = t; self.send({'type': 'beat', **self.net(), 'pads': self.pads(), 'hazards': list(self.hazards.values())})
        self.confirm(t); self.grant(t); self.trade(t)

    def net(self):
        """Who is on the road where, what is closed, and which floor broken robots hold for good."""
        return {'traffic': [{'robot': k, 'key': self.floor.r[k].key, 'i': b['i'], 'left': b['left'], 'service_s': round(max(0.0, self.tasks[b['task']]['left_s']-b['served']), 1) if b['task'] else 0.0} for k, b in self.bots.items() if b['n'] is not None and b['state'] not in ('FAULT', 'DISABLED', 'TOWED', 'REPAIR')],
                'wrecks': [{'robot': k, 'key': self.floor.r[k].key, 'from': self.floor.tail[k], 'to': self.floor.auth[k]} for k in sorted(self.floor.broken) if self.bots[k]['state'] == 'FAULT'], 'closed': sorted(self.closed)}

    def grant(self, t):
        to = {}; first = self.starved(t); busy = [k for k, b in self.bots.items() if b['n'] is not None and b['state'] not in ('FAULT', 'DISABLED', 'TOWED')]
        for k in sorted(busy, key=lambda k: (min(self.bots[k]['slack'], E['urgent_pct']) if self.bots[k]['slack'] is not None else E['urgent_pct'], self.bots[k]['wait'] or t)):      # short of battery goes first, then who has waited longest
            b, r = self.bots[k], self.floor.r[k]; may = b['cap'] is None and b['state'] != 'REPAIR' and self.floor.auth[k] not in [s for s, _ in r.stops[b['done']:]]; who = self.danger(k, r, t) if may else None
            if may and not who and first and k != first and not (b['slack'] is not None and b['slack'] < E['urgent_pct']) and self.enters(k, first):
                may, who = False, first
            if r.key[1] == 'REPAIR':                                             # a repaired robot stays on the pad until its tower has driven off
                who = next((x for p in self.floor.pair if k in p for x in p-{k}), None) or who
            who = self.floor.advance(k, b['i'], may and not who) or who; b['wait'] = (b['wait'] or t) if who else None
            if who and b.get('stranded_returner') and b['slack'] is not None and b['slack']<=E['urgent_pct'] and t>=b.get('yield_probe_after',-1):
                b['yield_probe_after']=t+2
                # The first unsafe-order dependency need not be the robot with an actionable safe retreat.
                for j in [who]+[j for j in sorted(self.bots) if j not in (k,who)]:
                    if self.yield_for_battery(k,j,t):break
            if b['blocked'] and b['code'] != 'closed' and t-b['blocked'] > A['blocked_s']:      # the robot says that wrecks alone close every road, and it has had time to look again
                self.fault(k, f"no way home: blocked for good by broken {', '.join(b['by'])}" if b['by'] else 'no way home: the roads are closed', t, 'WRECK'); continue
            if b['blocked'] and b['code'] == 'closed' and b['i'] != r.shelter and t-b['blocked'] > RULE['wait_limit_s'] or who in self.final and t-max(b['wait'], self.final[who]) > RULE['wait_limit_s']:      # what is in the way could have been cleared, but was not in all this time
                self.fault(k, f"no way home for {RULE['wait_limit_s']} s because of {', '.join(b['by']) if b['blocked'] else who}", t, 'WAITED TOO LONG'); continue
            if self.floor.auth[k] == 0 and b['task'] and t-b['since'] > Q['stuck_s'] and b['state'] == 'RESERVED':
                q = self.tasks[b['task']]; self.send({'type': 'release', 'robot': k, 'task': q['id'], 'version': q['version']}); self.home(k, b)
                self.drop(q, f'{k} did not get out of its bay', t); continue
            to[k] = [b['n'], b['rev'], self.floor.auth[k], who, who if who in self.hazards else self.floor.where(k, who) if who else None]
            if b.get('route') and b['told'] < t:                                 # repeated until the robot reports the new version of its route
                b['told'] = t+.5; self.send(b['route'])
        for p in list(self.floor.pair):                                          # the exemption ends as soon as the two are apart
            if not self.floor.trailer and self.apart(*p):
                self.floor.pair.discard(p)
        if to:
            self.send({'type': 'grants', 't': round(t, 3), 'to': to})

    def yield_for_battery(self,k,j,t):
        """Only a real urgent held returning recovery and an actual hazard-blocked ordinary job may request cooperative yield.
        Probe the existing Traffic.swap and first Traffic.advance, restore the exact original reservation regardless of result. No drive authorization is granted by this probe.
        """
        b=self.bots[k]; f=self.floor
        if j==k or j not in self.bots or not b.get('stranded_returner') or b['task'] is not None or b['n'] is None or b['slack'] is None or b['slack'] > E['urgent_pct'] or b.get('busy') is not False or t-b['at']>.5 or b['i']!=f.auth[k] or b['wait'] is None or t-b['wait']<E['lead_s']:return False
        z=self.bots[j]; q=self.tasks.get(z['task']); r=f.r[j]; h=f.auth[j]
        if not q or q['role']!='task' or q['robot']!=j or q['state']!='UNDER WAY' or q.get('load') or q.get('pair') or z['served'] or z['state']!='BUSY' or z.get('busy') is not False or t-z['at']>.5 or z['i']!=h or z['wait'] is None or t-z['wait']<E['lead_s'] or t<z.get('yield_asked',-1) or j in PAY['robots'] or j in f.gone or j in f.wide or any(j in p for p in f.pair) or j in self.book.at.values():return False
        hazard=self.danger(j,r,t)
        if not hazard:return False
        closed=tuple(sorted(self.closed|{self.hazards[hazard]['place']})); candidate=route(r.key,h,'home',closed)
        if candidate is None or candidate.last<=h or any(apart(candidate.xy[h+1:],g['box']).min() < (HZ['keep_robot_m'] if g['kind']=='robot' else HZ['keep_m']) for g in self.hazards.active(t) if g['id']!='BOT-'+j):return False
        old=(r,f.tail[j],h); returning=(f.r[k],f.tail[k],f.auth[k])
        if not f.swap(j,candidate):return False
        try:
            # Directly reservable complete home leg, not a request that could trap a second robot at its next hold.
            safe=not f.advance(j,z['i'],True) and f.auth[j]==candidate.last
            if safe:
                # Counterfactual ONLY: successful ordinary HOME of this robot would release the dependency.
                # Nothing is released in the real state until the real robot completes and reports HOME.
                f._put(j,Parked(self.bay(j)),0,0)
                safe=not f.advance(k,b['i'],True) and f.auth[k]>returning[2]
        finally:
            f._put(j,*old); f._put(k,*returning)
        if not safe:return False
        z['yield_asked']=t+2;self.say('YIELD REQUEST',j,for_robot=k,task=q['id'],version=q['version'],hold=h,why='urgent held recovery and safe direct home alternative whose completed release admits its next hold')
        self.send({'type':'battery_yield','robot':j,'returner':k,'task':q['id'],'version':q['version'],'n':z['n'],'rev':z['rev'],'hold':h,'closed':closed,'until':t+1.5});return True

    def starved(self, t):
        """The robot whose turn it is now: ready, a task for it, but passed over for too long because of others in front of its bay. Only one at a time and only for a while, so that this can never bring the others to a stop."""
        self.over = {k: v for k, v in self.over.items() if self.bots[k]['state'] in ('IDLE', 'BIDDING', 'OFFERED') and self.bots[k]['task'] is None and t-v[1] < 2*STARVED['look_s']}
        self.over = self.over if any(q['state'] in ('QUEUED', 'AUCTION') for q in self.tasks.values()) else {}      # nothing to do for anybody: nobody is passed over
        if self.turn and (self.turn[0] not in self.over or t > self.turn[1]+STARVED['keep_s']):
            self.turn = None
        if not self.turn and (k := min((k for k, v in self.over.items() if t-v[0] > STARVED['after_s']), key=lambda k: self.over[k][0], default=None)):
            self.turn = k, t+STARVED['keep_s']; self.say('FIRST', k, bay=self.bay(k), passed_over_s=round(t-self.over[k][0], 1), why='the floor in front of its bay is kept free until it is out')
        return self.turn[0] if self.turn and t <= self.turn[1] else None

    def enters(self, k, first):
        """Would the next piece of robot k's way lie in front of the bay of `first`, where it does not stand yet?"""
        f = self.floor; r, w = f.r[k], self.over[first][2]; h = next(x for x in w.holds if x > 0); a = f.auth[k]; b = next((x for x in r.holds if x > a), a); m = near(r, w, SEP)[0]
        return b > a and bool(m[a//S:b//S+1, :h//S+1].any()) and not m[f.tail[k]//S:a//S+1, :h//S+1].any()

    def apart(self, a, z):
        f = self.floor; tow = [k for k in (a, z) if any(s[1] == 'drop' for s in f.r[k].stops)]      # both, when a robot that broke down while towing is fetched
        return all(self.bots[k]['done'] >= 2 for k in tow) and not near(f.r[a], f.r[z], SEP)[0][f.tail[a]//S:f.auth[a]//S+1, f.tail[z]//S:f.auth[z]//S+1].any()

    def danger(self, k, r, t):
        """Name of a known hazard on the next piece of robot k's way."""
        a = self.floor.auth[k]; b = next((h for h in r.holds if h > a), a)
        return next((h['id'] for h in self.hazards.active(t) if h['kind'] != 'robot' and b > a and apart(r.xy[a:b+1], h['box']).min() < HZ['keep_m']), None)

    def on_reroute(self, k, b, m, t):
        """Exchange the rest of a robot's route, from the end of its reserved floor on. The robot cannot be beyond that point, so it does not have to be asked first; its later messages carry the new version."""
        if m['n'] != b['n'] or m['rev'] != b['rev']:
            return
        b['blocked'] = None; old = self.floor.r[k]; h = self.floor.auth[k]; r = route(old.key, h, m['goal'], keyed(m['closed'])) if h else None
        if m['goal'] in G and m['goal'] not in self.pads(k):                     # a shelter that is taken or needed by now
            return self.say('NO REROUTE', k, why='somebody else needs that place', goal=m['goal'], because=m['why'])
        if m['goal'].startswith('LOAD:') and not ((q := self.tasks.get(b['task'])) and q.get('to') == m['goal'][5:] and q['phase'] == 'bring' and self.book.at.get(q['load']) == k and self.book.on(q['to']) is None and not self.taken(q['to'], k)):
            return self.say('NO REROUTE', k, why='the place is taken, or the books do not have this load on the robot', goal=m['goal'], because=m['why'])
        ok = r is not None and self.floor.swap(k, r)
        if not ok:
            return self.say('NO REROUTE', k, why='others could be blocked for good' if r else 'no turn possible here', goal=m['goal'], because=m['why'])
        self.say('REROUTE', k, goal=m['goal'], at=place(*map(float, r.xy[h])), closed=m['closed'], why=m['why'], before_m=round((old.last-h)*STEP, 1), after_m=round((r.last-h)*STEP, 1), rev=b['rev']+1, old=old.key, key=r.key); b['rev'] += 1; b['cap'] = None; b['left'] = not r.stops or b['done'] > 0
        b['route'] = {'type': 'route', 'robot': k, 'n': b['n'], 'rev': b['rev'], 'key': r.key, 'goal': m['goal'], 'closed': m['closed'], 'why': m['why']}; b['told'] = t+.5; self.send(b['route'])

    def pads(self, k=None):
        """Places off the lanes where a robot that will not get home may wait: no robot there or on its way there, and no known task that needs the place. k: who asks."""
        need = {pad_of(s) for q in self.tasks.values() if q['state'] not in (*FINAL, 'PLANNED', 'UNREACHABLE') for s in (q['station'], q['pair'], *((q['to'],) if q.get('to') else ()))}; repair = any(b['state'] in ('DISABLED', 'TOWED', 'REPAIR', 'CHECK') for b in self.bots.values()) or any(q['role'] == 'recovery' and q['state'] not in FINAL for q in self.tasks.values())
        wreck = [r.xy[self.floor.tail[j]:self.floor.auth[j]+1] for j in self.final if (r := self.floor.r[j])]; need |= {s for s in OFF_LANE for xy in wreck if np.hypot(*(xy-G[s]['work'][:2]).T).min() < SEP}
        return [s for s in OFF_LANE if s not in need and not self.taken(s, k)]+['REPAIR']*(not repair and not self.taken('REPAIR', k))

    def taken(self, station, but=None):
        """Is another robot on its way to this station, or still standing there?"""
        return any(b['n'] is not None and b['state'] != 'FAULT' and r.stops and pad_of(r.station_id) == pad_of(station) and b['i'] <= r.station+20 for b, r in ((b, self.floor.r[k]) for k, b in self.bots.items() if k != but)) \
            or any(o.get('to') and o['robot'] not in (None, but) and o['state'] not in FINAL and pad_of(o['to']) == pad_of(station) for o in self.tasks.values())      # Phase 8: a load is on its way there

    def full(self, q):
        """Are as many docking tasks under way as cameras and pose estimation may run at once? The next one waits in the list, not on the road."""
        return q['station'] in DOCKS and sum(o['station'] in DOCKS and o['robot'] is not None and o['state'] not in FINAL for o in self.tasks.values()) >= DOCK['active']

    def ready(self, q):
        """Could any free robot leave its bay for this task right now? As long as none can, the task waits in the list instead of a robot waiting in its bay with an award, at the expense of its battery."""
        free = [k for k, b in self.bots.items() if b['state'] == 'IDLE' and b['task'] is None]; who = [self.floor.free_exit(k, r) for k in free if (r := route(self.bay(k), q['station'], ()))]
        return not free or None in who or any(w in self.final for w in who)      # a wreck in front of the bays never drives away: then the robots have to say themselves whether there is a way round it

    def trade(self, t):
        a = self.open
        if a is None:
            q = sorted((q for q in self.tasks.values() if q['state'] == 'QUEUED' and (t >= q['retry'] or q.get('jam') and self.cleared(q, t)) and not self.taken(q['station']) and not self.full(q) and not self.waits_for_load(q, t)), key=lambda q: (-q['priority'], q['due'] or 1e9, q['at'], q['id']))
            for q in q[:3]:
                if self.ready(q):
                    self.announce(q, t); break
                if not q['held']:
                    q['held'] = True; self.say('HELD', task=q['id'], code='EXIT', why='no free robot can leave its bay at the moment')
        elif a['phase'] == 'bids' and (t >= a['closes'] or all(k in a['bids'] or k in a['passes'] for k, b in self.bots.items() if b['state'] != 'FAULT')):
            self.decide(t)
        elif a['phase'] == 'award' and t >= a['confirm']:
            self.withdraw('did not confirm the award'); self.decide(t)

    def cleared(self, q, t):
        """The last auction of this task failed only because of robots in front of the bays: is one of these ways out free now?"""
        if t < q['jam']['next']:
            return False
        q['jam']['next'] = t+.5; return any(self.bots[k]['state'] == 'IDLE' and self.bots[k]['task'] is None and self.floor.free_exit(k, route(*way)) is None and self.could_go(k, route(*way)) for k, way in q['jam']['ways'].items())

    def could_go(self, k, r):
        """Would the award succeed now? The same question as in decide(): the first piece is free and nobody could get stuck for good."""
        ok = self.floor.set(k, r) and not self.floor.advance(k, 0); self.floor.set(k, Parked(self.bay(k))); return ok

    def freight(self, q):
        """What a robot has to know about the load of a task."""
        return {'load': q['load'], 'to': q['to'], 'phase': q['phase'], 'token': self.book.token[q['load']]} if q.get('load') else {}

    def announce(self, q, t):
        self.count += 1; self.open = {'id': self.count, 'task': q, 'phase': 'bids', 'opened': t, 'closes': round(t+A['window_s'], 3), 'bids': {}, 'passes': {}, 'skip': {}, 'help': {}, 'winner': None}; q['state'] = 'AUCTION'; q['jam'] = None; q['rounds'] += 1; net = self.net()
        self.send({'type': 'announce', 'auction': self.count, 'task': q['id'], 'station': q['station'], 'priority': q['priority'], 'service_s': q['left_s'], 'joint_s': q['joint_left'], 'due': q['due'], 'closes': self.open['closes'], **({'pair': q['pair'], 'needs': q['needs']} if self.joint(q) else {}), **self.freight(q), **net})
        self.say('ANNOUNCE', auction=self.count, type='normal', task=q['id'], station=q['station'], kind=q['kind'], round=q['rounds'], service_s=q['left_s'], closed=sorted(self.closed), working=[o['robot'] for o in net['traffic']], broken=sorted(self.floor.broken))

    def decide(self, t):
        """Give the task to the best valid bid. Task, robot and route are reserved in one step; nothing else runs in between."""
        a = self.open; q = a['task']
        if a['phase'] == 'bids':
            a['phase'] = 'award'
            for k, b in self.bots.items():
                if k not in a['bids'] and k not in a['passes']:
                    self.say('PASS', k, auction=a['id'], task=q['id'], code='fault' if b['state'] == 'FAULT' else 'silent', reason='out of service' if b['state'] == 'FAULT' else 'no answer in time')
        jam = {}; second = sorted((h['total'], j) for j, h in a['help'].items() if h and h['code'] == 'yes') if self.joint(q) else []; alone = False
        for key, k in sorted((m['total'] if self.policy == 'cost' else m['distance_m'], k) for k, m in a['bids'].items() if k not in a['skip']):      # equal bids: the lower robot number
            b, way = self.bots[k], keyed(a['bids'][k]['key']); why = 'bid expired' if t > a['bids'][k]['expires'] else 'robot no longer free' if b['state'] == 'FAULT' or b['task'] else None
            if not why and k in self.kept and t < self.kept[k][2]:
                why = f'kept free as the second robot for {self.kept[k][0]}'
            if not why and self.joint(q) and not [j for _, j in second if j != k and self.bots[j]['task'] is None]:
                why = 'no other robot could be the second one now'; alone = True
            if not why and not self.floor.set(k, route(*way)):
                why = 'its route could block others for good just now'; jam[k] = way
            if not why and (who := self.floor.advance(k, 0)):                    # it gets its first piece of floor together with the task, or neither
                self.floor.set(k, Parked(self.bay(k))); why = f'cannot leave its bay now, {who} is in the way'; jam[k] = way; self.over[k] = self.over.get(k, (t,))[0], t, route(*way)
            if why:
                a['skip'][k] = why; self.say('SKIP', k, auction=a['id'], task=q['id'], why=why); continue
            assert q['robot'] is None and b['task'] is None and q['state'] == 'AUCTION'; q['state'] = 'AWARDED'; b.update(task=q['id'], n=None, rev=0, i=0, done=0, left=False, wait=None, cap=None, since=t, route=None); a.update(winner=k, confirm=t+A['accept_s']); self.over.pop(k, None)
            if second:                                                           # nobody else gets the second robot until the owner has asked it
                j = next(j for _, j in second if j != k and self.bots[j]['task'] is None); self.kept[j] = q['id'], k, t+HUB['joint']['patience_s']; self.say('KEPT', j, task=q['id'], auction=a['id'], why=f'second robot for {k}')
            q['poor'] = None; self.say('AWARD', k, auction=a['id'], type='normal', task=q['id'], station=q['station'], policy=self.policy, value=key, bids=len(a['bids']), after_s=round(t-a['opened'], 2), closed=way[2]); self.own(q, k, 'award'); self.send({'type': 'award', 'auction': a['id'], 'robot': k, 'task': q['id'], 'version': q['version'], 'station': q['station'], 'left_s': q['left_s'], 'joint_s': q['joint_left'], 'pair': q['pair'], 'needs': q['needs'], 'known': q['known'], 'key': way, **self.freight(q)}); return
        self.send({'type': 'closed', 'auction': a['id'], 'winner': None}); self.open = None; codes = [c for c, _ in a['passes'].values()]; up = [k for k, b in self.bots.items() if b['state'] != 'FAULT']; never = {'unreachable', 'closed', 'skill', 'fault', 'silent'}
        no = {'unreachable', 'closed', *['skill']*(q['station'] in DOCKS or bool(q.get('load')))}; far = len(codes) == len(up) and set(codes) <= no; pair = self.joint(q) and any(('yes' if k in a['bids'] else a['passes'].get(k, ['silent'])[0]) not in never and (a['help'].get(j) or {'code': 'silent'})['code'] not in never for k in up for j in up if j != k)
        lone = self.joint(q) and not far and not pair; q['blocked'] += far or lone; free = any(b['state'] in ('IDLE', 'BIDDING') for b in self.bots.values()); q['alone'] = q.get('alone', 0)+1 if alone else 0
        wait = STARVED['look_s'] if jam else A['retry_s']*2**min(q['alone'], 3); q.update(state='QUEUED', retry=t+wait if free or lone else 1e9, jam={'next': t+Q['exit_s'], 'ways': jam} if jam else None)      # nobody free: wait for the first robot that is
        self.say('NOBODY', auction=a['id'], type='normal', task=q['id'], reasons={**{k: c for k, (c, _) in a['passes'].items()}, **{k: 'way out taken' for k in a['skip']}}, again=f'in {wait} s' if free else 'when a robot is free')
        poor = 'battery' in codes and not far and len(codes) == len(up) and set(codes) <= no | {'battery'} and all(self.bots[k]['state'] in ('IDLE', 'BIDDING') for k in up) and all(self.bots[k]['pct'] >= B['charge_to_pct']-1 for k, (c, _) in a['passes'].items() if c == 'battery')
        q['poor'] = (q.get('poor') or t) if poor else q.get('poor')              # nobody works, and who could get there is full and still has too little battery: charging does not help any more
        shut = jam and all(self.bots[k]['state'] in ('IDLE', 'BIDDING') for k in up); q['shut'] = (q.get('shut') or t) if shut else None      # the way is blocked, and nobody is out there who could still clear it
        if poor and t-q['poor'] > RULE['wait_limit_s']:
            q['state'] = 'UNREACHABLE'; self.say('UNREACHABLE', task=q['id'], station=q['station'], code='BATTERY', why=f"too far for the full battery of every robot that has a road there, for {RULE['wait_limit_s']} s; tried again when a hazard or an extra load is gone")
        elif shut and t-q['shut'] > RULE['wait_limit_s']:
            q['state'] = 'UNREACHABLE'; self.say('UNREACHABLE', task=q['id'], station=q['station'], code='NO WAY OUT', why=f"every robot stands in its bay and no way to it can be given without locking the hall, for {RULE['wait_limit_s']} s; tried again when a hazard is gone")
        elif q['blocked'] >= A['give_up']:
            blind = set(codes) == {'skill'}; code = 'NO PARTNER' if lone else ('NO FORK' if q.get('load') else 'NO CAMERA') if blind else 'CLOSED' if 'closed' in codes else 'WRECK' if self.final else 'NO ROAD'; why = f"no pair of robots can do it at {q['station']} and {q['pair']}" if lone else ('no working robot can move this load' if q.get('load') else 'no working robot has a docking camera') if blind else 'no open road'
            if self.hazards.active(t):                                           # may open again
                q['state'] = 'UNREACHABLE'; self.say('UNREACHABLE', task=q['id'], station=q['station'], code=code, why=why+'; tried again when a hazard is gone')
            else:
                q['state'] = 'FAILED'; self.say('FAILED', task=q['id'], code=code, why=f"{why} in {q['blocked']} auctions")

    def withdraw(self, why):
        a = self.open; k = a['winner']; a['skip'][k] = why; a['winner'] = None; self.own(a['task'], None, why); a['task']['state'] = 'AUCTION'; self.home(k, self.bots[k]); self.say('WITHDRAWN', k, auction=a['id'], task=a['task']['id'], why=why)

    def cancel(self, q, t, heard=False):
        """A task that a robot has is cancelled in two steps: the robot is asked, again and again, and the task counts as cancelled when it has answered (on_cancelled) or has lost the task. Until then it keeps its owner, on_commit gives it to nobody else."""
        if q['state'] in FINAL:
            q['cancel'] = None; return self.say('CANCEL REFUSED', task=q['id'], why=f"already {q['state']}")
        if q['robot'] and not heard:
            if t >= q.get('ask', 0):
                'ask' in q or self.say('CANCEL ASKED', q['robot'], task=q['id'], was=q['state']); q['ask'] = t+.5; self.send({'type': 'cancel', 'task': q['id']})
            return
        if 'check' in q:                                                         # it is set down already: first the rails, then there is nothing left to cancel
            return
        q['cancel'] = None
        if self.open and self.open['task'] is q:
            self.send({'type': 'closed', 'auction': self.open['id'], 'winner': None}); self.open = None
        self.kept = {x: v for x, v in self.kept.items() if v[0] != q['id']}; self.say('CANCELLED', q['robot'] or '', task=q['id'], was=q['state']); q['state'] = 'CANCELLED'
        if q['robot']:
            self.bots[q['robot']]['task'] = None
        if q.get('phase') == 'bring' and (k := self.book.at.get(q['load'])) in self.bots:
            self.give_back(q, k, t)

    # --- trouble
    def on_disabled(self, k, b, m, t):
        """A robot cannot drive any more but still answers. It needs only the floor it stands on; its work goes back into the list with what is left of it."""
        if m['n'] <= b['down']:                                                  # an old copy
            return
        b['down'] = m['n']; q = self.tasks.get(b['task']); f = self.floor; b['state'] = 'DISABLED'; b['cap'] = None; f.auth[k] = max(f.tail[k], min(f.auth[k], m['i']+BRAKING)); f.broken.add(k); self.say('DISABLED', k, cause=m['cause'], place=m['at'], task=b['task'], pct=m['pct'], **({'closes': m['closes']} if 'closes' in m else {}))
        if q and q['robot'] == k and q['state'] not in FINAL:
            if q['role'] == 'task':
                q['left_s'], q['known'] = m['left_s'], m.get('known', True); q['work'] += [[k, m['served_s']]]*(m['served_s'] > 0)
            self.drop(q, f"{k}: {m['cause']}", t)
            for v in [v for v in f.gone if frozenset((k, v)) in f.pair]:
                self.uncouple(k, v, None)
        b['task'] = None

    def fault(self, k, cause, t, code='BROKEN'):
        """This robot is out for good. Its floor stays reserved and others plan around it. What is left of its task goes back into the list."""
        b = self.bots[k]; r = self.floor.r[k]; i0, i1 = self.floor.tail[k], self.floor.auth[k]; roads = sorted({place(*map(float, r.xy[i])) for i in range(i0, i1+1, 4)}-{c['id'] for c in D['chargers']}); q = self.tasks.get(b['task'])
        # Permanent FAULT is still declared on time. Initially retain all existing reservations.
        # Only a separate local actuator + independent localisation certificate can later release unused floor.
        f=self.floor
        if (self.isolation_request is not None and cause.startswith('no sign of life from its agent') and k not in PAY['robots'] and b['n'] is not None and b['state'] not in ('DISABLED','TOWED','TOWING','REPAIR') and k not in f.gone and k not in f.wide and not any(k in pair for pair in f.pair) and k not in self.book.at.values()):
            req=dict(robot=k,requested=t,last_stamp=b['at'],last_i=b['i'],key=r.key,tail=i0,auth=i1)
            self.isolation_pending[k]=req;self.isolation_request(req)

        b['state'] = 'FAULT'; self.final[k] = t; self.kept = {x: v for x, v in self.kept.items() if k not in (x, v[1])}; self.floor.broken.add(k); self.say('FAULT', k, code=code, cause=cause, place=place(*map(float, r.xy[min(b['i'], r.last)])), blocks=roads, task=b['task']); self.send({'type': 'out', 'robot': k})
        for o in list(self.tasks.values()):                                      # nobody can get at a load on a robot that is out for good
            if o.get('phase') == 'bring' and o['state'] not in FINAL and 'check' not in o and self.book.at.get(o['load']) == k:
                self.spoil(o, 'LOAD ABOARD', f"{o['load']} is on {k}: {cause}")
        if self.open and self.open['phase'] == 'award' and self.open['winner'] == k:
            a = self.open; a['skip'][k] = cause; a['winner'] = None; self.own(q, None, cause); q['state'] = 'AUCTION'; b['task'] = None; return self.decide(t)
        b['task'] = None
        if q and q['robot'] == k and q['state'] not in FINAL and 'check' not in q:
            if q['role'] == 'task':
                q['lost'] += 1; q['work'] += [[k, b['served']]]*(b['served'] > 0); q['left_s'] = round(q['left_s']-b['served'], 2); self.back(q, f'{k}: {cause}', t)
                if q['lost'] > A['requeue']:
                    q['state'] = 'FAILED'; self.say('FAILED', task=q['id'], why=f'{k}: {cause}')
            else:
                self.drop(q, f'{k}: {cause}', t)
        if all(o['state'] == 'FAULT' for o in self.bots.values()):
            for q in self.tasks.values():
                if q['state'] not in FINAL:
                    q['state'] = 'FAILED'; self.say('FAILED', task=q['id'], why='no working robot left')

    def certify_isolated(self, t):
        if self.isolation_observe is None:return
        for k,req in list(self.isolation_pending.items()):
            f=self.floor;b=self.bots[k]
            if t-req['requested']>6.0 or b['state']!='FAULT' or k in f.gone or any(k in p for p in f.pair) or f.r[k].key!=req['key'] or f.tail[k]!=req['tail'] or f.auth[k]!=req['auth']:
                self.isolation_pending.pop(k);continue
            pair=self.isolation_observe(req,t)
            cert=certified_interval(req,*pair,f.r[k],t,BRAKING,SEP) if pair else None
            if cert is None:continue
            lo,hi,evidence=cert;f.tail[k],f.auth[k]=lo,hi;self.shared=-9.0;self.isolation_pending.pop(k)
            self.say('ISOLATED FOOTPRINT',k,old=[req['tail'],req['auth']],new=[lo,hi],**evidence)
            for b0 in self.bots.values():
                if b0['blocked'] and k in b0['by']:b0['blocked']=None
            for q in self.tasks.values():
                if q['state']=='QUEUED':q['retry']=min(q['retry'],t)

    def stop_all(self, k, cause, t):
        """A robot that has lost its position or left its path may be on floor that belongs to others. Everybody stops."""
        self.halted = True; self.bots[k]['state'] = 'FAULT'; self.send({'type': 'estop'}); self.say('FAULT', k, cause=cause, action='all robots told to stop')

    def deadline(self, t):
        """The run is over. What is still open is closed as failed, by name: nothing may just disappear."""
        for q in self.tasks.values():
            if q['state'] not in (*FINAL, 'UNREACHABLE'):
                was, q['state'] = q['state'], 'FAILED'; self.say('FAILED', q['robot'] or '', task=q['id'], code='TIME LIMIT', why=f'still {was} when the run ended', was=was)

    def finished(self):
        """Every task settled, nothing announced for later, and every healthy robot at home."""
        return self.halted or all(q['state'] in FINAL or q['state'] == 'UNREACHABLE' and not self.clear for q in self.tasks.values()) and all(b['state'] == 'FAULT' or b['n'] is None and b['state'] in ('IDLE', 'CHARGING') for b in self.bots.values())
