#!/usr/bin/env python3
"""One drivable path per mission (bay -> station -> bay) on Phase 1's directed lane graph.

Two lanes meet where their centre lines cross, and that corner is rounded with an arc. Phase 1's graph joins lanes with straight
diagonals, which pass rack corners at 0.52 m; this way every path keeps at least 0.65 m to every solid.
A robot reverses straight out of a bay or station, turns on the spot and then joins the lane.
New in Phase 4: roads can be closed, and every route knows how long it takes and how much energy it needs without waiting (Route.t, Route.e).
New in Phase 7: the way to a docking station (config/docking.yaml) has the same shape, but its last straight is a section of its own (Route.dock), which the docking supervisor drives.
New in Phase 8: from the pad where a load was taken a route can go on to the pad where it belongs, and home from there (Cut, goal 'LOAD:' and the station).
New in Phase 5: a route can be cut at a hold line and lead somewhere else from there (Cut), a tower's route to a broken robot, to the repair bay and home (Tow),
and the way home from the repair bay (Leave). A route's key says how it was made, so every process builds the same path from the same key.
Run this file for the self-check over all 240 bay/station pairs; it also writes maps/routes.pkl, so that no robot has to plan them again at start-up."""
import functools
import hashlib
import heapq
import math
import os
import pickle
import sys

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'world', 'scripts'))
import layout as L
import validate as V

STEP = 0.05                        # path sample spacing
R_MAX = 0.8                        # corner radius where there is room
HOLD, QUEUE = 0.55, 1.3            # hold line this far before a lane ends; further ones behind it for queueing
D = L.load(); N, E = L.route_graph(D); G = L.goals(D); J = D['junctions']; ROADS = {r['id']: r for r in D['roads']}
KIND = {(e['from'], e['to']): e['kind'] for e in E}
NEXT = {}
for _e in E:
    NEXT.setdefault(_e['from'], []).append((_e['to'], _e['length']))
# Repair bay: a one-way loop on the free floor south of road S3. Robots drive in, stop on the up leg facing north, and drive on; nobody reverses. Not a shortcut for anybody else.
PAD, PIN, AXLES, TOW_SPEED = (19.9, 3.3, 90), .35, .70, .2      # where the broken robot is left; hitch point ahead of and behind an axle; distance between two coupled robots; m/s while towing
BODY, BODY_HIGH = (float(yaml.safe_load(open(os.path.join(ROOT, 'config', 'fleet.yaml')))['robot'][k]) for k in ('radius', 'height'))
AXLES_MIN = AXLES-.08              # two coupled robots never get closer: 5 cm between the bodies. The same limit as in sim.py
REVERSE = 3.3                      # m, longest way back to the hitch. A tower may back up a one-way aisle from its open end: it faces the lane's direction all the time, and nobody else can be there, the broken robot closes the lane
FREE = .55                         # m from a robot's centre to every solid on free floor; 0.10 m more than the limit in config/fleet.yaml
APART = .90                        # m between the centres of two robots, as limits.robot_gap_m in config/fleet.yaml; for a tower on its way to the hitch nobody else checks it
J.update({'R-A': [17.6, 7.3], 'R-B': [17.6, 1.9], 'R-C': [19.9, 1.9], 'R-D': [19.9, 7.3]}); ROADS.update({'RPI': {'id': 'RPI', 'from': 'R-A', 'to': 'R-B', 'rule': 'one_way', 'width': 2.4}, 'RPO': {'id': 'RPO', 'from': 'R-C', 'to': 'R-D', 'rule': 'one_way', 'width': 2.4}})
N.update({'RPI.F.start': [17.6, 5.75], 'RPI.F.end': [17.6, 1.9], 'RPO.F.start': [19.9, 1.9], 'RPO.F.end': [19.9, 5.6], 'REPAIR.approach': list(PAD[:2]), 'REPAIR.exit': list(PAD[:2])}); G['REPAIR'] = {'id': 'REPAIR', 'work': PAD, 'approach': PAD, 'exit': PAD}
for _a, _b in (('S2.F.end', 'RPI.F.start'), ('S3.R.end', 'RPI.F.start'), ('A2S.F.end', 'RPI.F.start'), ('RPI.F.start', 'RPI.F.end'), ('RPI.F.end', 'RPO.F.start'), ('RPO.F.start', 'REPAIR.approach'), ('REPAIR.exit', 'RPO.F.end'), ('RPO.F.start', 'RPO.F.end'), ('RPO.F.end', 'S3.F.end'), ('RPO.F.end', 'S3.R.end')):
    KIND[_a, _b] = 'repair'; NEXT.setdefault(_a, []).append((_b, math.dist(N[_a], N[_b])))
DOCK = yaml.safe_load(open(os.path.join(ROOT, 'config', 'docking.yaml'))); DOCKS = DOCK['stations']      # new in Phase 7: pads where the last straight is driven by camera. Each is a second name for an existing pad: every other route stays as it was
for _s, _c in DOCKS.items():
    _own = lambda n: _s+n[len(_c['pad']):] if n.startswith(_c['pad']+'.') else n
    G[_s] = {**G[_c['pad']], 'id': _s}; N.update({_own(n): q for n, q in list(N.items())})
    for _e in E:
        if (_a := _own(_e['from']), _b := _own(_e['to'])) != (_e['from'], _e['to']):
            KIND[_a, _b] = _e['kind']; NEXT.setdefault(_a, []).append((_b, _e['length']))
pad_of = lambda s: DOCKS[s]['pad'] if s in DOCKS else s                          # the piece of floor behind a station's name
GATES = {g: ((J[ROADS[g]['from']][0]), 5.65) for g in ('GATE-A', 'GATE-B')}      # opening centre, on the rail line


def gate_at(x, y):
    """Name of the gate whose opening contains this point, else None."""
    return next((g for g, (gx, gy) in GATES.items() if abs(x-gx) < 1.3 and abs(y-gy) < 0.75), None)


@functools.lru_cache(20000)
def place(x, y):
    """Human-readable name of a location: bay, gate, junction or road."""
    if y < 3.0 and x < 16.5:
        return min(D['chargers'], key=lambda c: abs(c['work'][0]-x))['id']
    if 16.5 < x < 21.6 and y < 5.8:
        return 'REPAIR'
    j = min((k for k in J if k[0] == 'J'), key=lambda k: math.dist(J[k], (x, y)))
    if gate_at(x, y) or math.dist(J[j], (x, y)) < 1.7:
        return gate_at(x, y) or j

    def off(r):
        a, b = np.array(J[r['from']]), np.array(J[r['to']]); t = np.clip(np.dot((x, y)-a, b-a)/np.dot(b-a, b-a), 0, 1); return np.hypot(*(a+t*(b-a)-(x, y)))
    return min((r for r in ROADS.values() if r['id'][:2] != 'RP'), key=off)['id']


LANES = {k[:-6]: (np.array(N[k], float), np.array(N[k[:-6]+'.end'], float)) for k in N if k.endswith('.start')}


RAILS = [(k, float(a[0]), float(a[1]), float((b-a)[0]/np.hypot(*(b-a))), float((b-a)[1]/np.hypot(*(b-a))), float(np.hypot(*(b-a)))) for k, (a, b) in LANES.items()]      # name, start, direction, length

_RAILS = [np.array(c)[:, None] for c in list(zip(*RAILS))[1:]]


def lane_at(x, y, yaw, before=.02):
    """Name of the lane this pose is on, driving in its direction, else None. before: also this far into the junction in front of the lane."""
    c, s = math.cos(yaw), math.sin(yaw)
    for ln, ax, ay, ux, uy, n in RAILS:
        if c*ux+s*uy > .99 and abs(ux*(y-ay)-uy*(x-ax)) < .05 and -before <= (x-ax)*ux+(y-ay)*uy <= n+.02:
            return ln


def movement(r, z):
    """What a route uses at sample z: the name of the lane, 'S1.F>S2.F' for the way from one lane to another through a junction, else the name of the place."""
    at = lambda i: lane_at(*map(float, r.xy[i]), float(r.yaw[i]))
    if (ln := at(z)) or not (here := place(*map(float, r.xy[z]))).startswith('J-'):
        return ln or here
    first, last = next((a, b) for a, b, _ in r.sec if a <= z <= b); a = next((n for i in range(z, first-1, -1) if (n := at(i))), None); b = next((n for i in range(z, last+1) if (n := at(i))), None); return f'{a}>{b}' if a and b else here


def shortest(a, b, closed=()):
    """Node names of the shortest directed lane route. Other stations' pads and the repair bay are not a shortcut. closed: names of roads, single lanes (S3.F), junctions nobody may enter and single ways through a junction (S1.F>S2.F)."""
    loop = 'REPAIR' in a+b; lane = lambda k: '.'.join(k.split('.')[:2]); shut = lambda k, t: f'{lane(k)}>{lane(t)}' in closed or t.split('.')[0] in closed or '.'.join(t.split('.')[:2]) in closed or KIND[k, t] in ('junction', 'repair') and k.split('.')[0] in ROADS and ROADS[k.split('.')[0]]['to' if k.split('.')[1] == 'F' else 'from'] in closed
    q, came = [(0.0, a, '')], {}
    while q:
        c, k, p = heapq.heappop(q)
        if k in came:
            continue
        came[k] = p
        if k == b:
            break
        for t, w in NEXT.get(k, []):
            if (KIND[k, t] in ('lane', 'junction') or k == a or t == b or loop and KIND[k, t] == 'repair') and not (closed and shut(k, t)):
                heapq.heappush(q, (c+w, t, k))
    if b not in came:
        raise ValueError(f'no lane route {a} -> {b}')
    out = [b]
    while came[out[-1]]:
        out.append(came[out[-1]])
    return out[::-1]


def lane_dir(node):
    r, tag = node.split('.')[:2]; a, b = (np.array(J[ROADS[r][k]], float) for k in ('from', 'to')); u = (b-a)/np.hypot(*(b-a)); return u if tag == 'F' else -u


def bend(a, b, c):
    """Change of direction at b."""
    return (math.atan2(*(c-b)[::-1])-math.atan2(*(b-a)[::-1])+math.pi) % (2*math.pi)-math.pi


def off(p, a, b):
    """Distance from p to the line from a to b."""
    ax, ay, px, py = float(a[0]), float(a[1]), float(p[0]), float(p[1]); vx, vy = float(b[0])-ax, float(b[1])-ay; s = min(1.0, max(0.0, ((px-ax)*vx+(py-ay)*vy)/max(vx*vx+vy*vy, 1e-9))); return math.hypot(ax+s*vx-px, ay+s*vy-py)


@functools.lru_cache(None)
def solids(bay):
    """Everything a robot could hit, as in score.py, except the pedestal in the own bay: centre, cos and sin, half length and width, a row each."""
    b = np.array([b[1:6] for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if b[0] not in ('FLOOR', bay) and b[6] < BODY_HIGH], float); return [c[:, None] for c in (b[:, 0], b[:, 1], np.cos(b[:, 2]), np.sin(b[:, 2]), b[:, 3]/2, b[:, 4]/2)]


def room(xy, bay):
    """Distance from every point to the next solid."""
    x, y, c, s, l, w = solids(bay); u, v = xy[:, 0]-x, xy[:, 1]-y; return np.hypot(np.maximum(abs(c*u+s*v)-l, 0), np.maximum(abs(c*v-s*u)-w, 0)).min(0)


def against(xy):
    """Does this path lead against the lane it is in? Measured like score.py, which allows 0.1 m."""
    d = np.diff(xy, axis=0); f = np.hypot(*d.T); ax, ay, ux, uy, n = _RAILS; x, y = xy[:-1, 0]-ax, xy[:-1, 1]-ay; s = x*ux+y*uy; e = np.where((s > .3) & (s < n-.3), abs(y*ux-x*uy), 9); i = e.argmin(0); j = np.arange(len(f))
    return float(f[(e[i, j] < .65) & ((d[:, 0]*ux[i, 0]+d[:, 1]*uy[i, 0])/np.maximum(f, 1e-9) < -.45)].sum()) > .03


def corners(names, last, first=None):
    """Corner points of the route; `last` is the final straight-ahead point (the work pose). first: starts here, on the lane before the first node, not at the first node."""
    P = [np.array(N[names[0]], float)] if first is None else [np.array(first, float), np.array(N[names[0]], float)]
    for a, b in zip(names, names[1:]):
        if KIND[a, b] in ('junction', 'repair') and '.' in a and a.split('.')[0] in ROADS and b.split('.')[0] in ROADS and abs(np.dot(lane_dir(a), lane_dir(b))) < .5:
            P.append(np.array([N[b][0], N[a][1]] if abs(lane_dir(a)[0]) > .5 else [N[a][0], N[b][1]], float))
        P.append(np.array(N[b], float))
    P = [p for i, p in enumerate(P) if i == 0 or np.hypot(*(p-P[i-1])) > .02]
    for _ in range(2):                                   # a pad next to a junction: join the lane beside the pad, do not drive back to where the lane starts
        while len(P) > 2:
            q, c = P[1], P[2]; t = np.dot(P[0]-q, c-q)/np.dot(c-q, c-q)
            if t >= 1:
                del P[1]
                continue
            if t > .01:
                P[1] = q+t*(c-q)
            break
        P.reverse()
    P.append(np.array(last, float)); P = [p for i, p in enumerate(P) if i == 0 or np.hypot(*(p-P[i-1])) > .02]
    ang = bend; i = 1
    while i < len(P)-2:                                  # a sideways step under 0.5 m becomes a gentle diagonal
        if np.hypot(*(P[i+1]-P[i])) < .5 and ang(*P[i-1:i+2])*ang(*P[i:i+3]) < 0:
            del P[i:i+2]
        else:
            i += 1
    return [p for i, p in enumerate(P) if i in (0, len(P)-1) or abs(ang(P[i-1], p, P[i+1])) > .01]


def rounded(P):
    """Replace each corner by an arc, then sample every STEP metres."""
    out, radii = [P[0]], []
    for i in range(1, len(P)-1):
        a, b, c = P[i-1:i+2]; u, v = b-a, c-b; lu, lv = np.hypot(*u), np.hypot(*v); u, v = u/lu, v/lv; th = math.acos(np.clip(np.dot(u, v), -1, 1)); k = math.tan(th/2)
        t = min(R_MAX*k, lu*.5 if i > 1 else lu, lv*.5 if i < len(P)-2 else lv-.25); r = t/k; radii.append(r); s = 1 if u[0]*v[1]-u[1]*v[0] > 0 else -1; n = np.array([-u[1], u[0]])*s
        out += [b-u*t+n*r+r*(-n*math.cos(w)+u*math.sin(w)) for w in np.linspace(0, th, max(3, int(r*th/.02)))]
    out = np.array(out+[P[-1]]); s = np.r_[0, np.cumsum(np.hypot(*np.diff(out, axis=0).T))]; q = np.r_[np.arange(0, s[-1]-STEP/2, STEP), s[-1]]
    return np.c_[np.interp(q, s, out[:, 0]), np.interp(q, s, out[:, 1])], radii


def wide_turn(P):
    """For a tower: two corners the same way less than 2 x R_MAX apart are one long turn. With two lanes 1.3 m apart it has a radius of 0.65 m, and there the hinge folds further than in a single corner.
    The second corner moves outwards, so that the radius is R_MAX; after the turn a gentle diagonal leads back to the lane."""
    for i in range(1, len(P)-2):
        a, b, c, d = P[i-1:i+3]; u, v, w = ((q-p)/np.hypot(*(q-p)) for p, q in ((a, b), (b, c), (c, d))); wide = 2*R_MAX
        if np.hypot(*(c-b)) < wide-.01 and abs(u@v) < .1 and u@w < -.9 and np.hypot(*(d-c)) > wide+1:
            e = b+wide*v; return P[:i+1]+[e, e+wide*w, c+(wide+.6)*w]+P[i+2:]
    return P


def trail(xy, yaw, at):
    """Where the towed robot's centre goes, sample by sample: a trailer, pulled at its hitch point, its wheels only roll."""
    out = []; x, y = map(float, at); hx, hy = (xy-PIN*np.c_[np.cos(yaw), np.sin(yaw)]).T.tolist()
    for a, b in zip(hx, hy):
        f = PIN/math.hypot(a-x, b-y); x, y = a-(a-x)*f, b-(b-y)*f; out.append((x, y))
    return np.array(out)


def towed(r):
    """Smallest distance between the axles of tower and towed robot from the hitch to the repair bay: the towed one is a trailer, pulled at the hitch point, its wheels only roll forwards."""
    a, b = r.slow; u = np.c_[np.cos(r.yaw), np.sin(r.yaw)]; at = r.xy[a]-AXLES*u[a]; low = 9.0
    for i in range(a, b):                                                        # at b the tower has stopped; the last yaw is the pad's
        h = r.xy[i]-AXLES/2*u[i]; v = h-at; at = h-AXLES/2*v/math.hypot(*v); low = min(low, math.dist(at, r.xy[i]))
    return low


class Route:
    """xy, yaw: samples along the whole mission. sec: [(first, last, reverse?)]; neighbouring sections share a place, not an index.
    holds: samples where a robot may be told to wait. station: sample index of the work pose. slow: first and last sample of a stretch driven with another robot in tow. stops: [(sample, what)] where the robot has something to do before it may go on."""

    shelter = None                                                               # sample of a place off the lanes where the robot stops because its battery would not last to its bay
    dock = -1                                                                    # number of the section that is driven by camera, from the approach point to the pad
    slow = -1, -1; spot = None                                                   # spot: a tower on its way to the hitch, where the broken robot stands

    def __init__(self, bay, station, closed=()):
        self._new(bay, station, (bay, station, tuple(closed))); at = []
        for a, b in ((bay, station), (station, bay)):
            self._back(a); self._pad(shortest(a+'.exit', b+'.approach', closed), b); at.append(self.sec[-1][1])
        self._done(at[0])

    def _new(self, bay, station, key):
        self.bay, self.station_id, self.key = bay, station, key; self._xy, self._yaw, self.sec, self.radii, self.lanes, self.holds = [], [], [], [], [], set()

    def _add(self, p, a, back, join=False):
        """join: goes on in the running section, without a stop. Its first point is the last one already there."""
        i = sum(map(len, self._xy))
        if join:
            f, _, back = self.sec.pop(); self._xy.append(p[1:]); self._yaw.append(a[1:]); self.sec.append((f, i+len(p)-2, back)); return i-1
        self._xy.append(p); self._yaw.append(a); self.sec.append((i, i+len(p)-1, back)); return i

    def _back(self, a):
        """Straight back out of a bay or station."""
        g = G[a]; n = max(2, round(math.dist(g['work'][:2], g['exit'][:2])/STEP)+1); self._add(np.linspace(g['work'][:2], g['exit'][:2], n), np.full(n, math.radians(g['work'][2])), True)

    def _pad(self, names, to, first=None, join=False):
        """Forward along these lanes to the work pose of a station or bay. At a docking station the robot stops at the approach point, and the straight from there is a section of its own."""
        g = G[to]; self._lanes(names, g['approach' if to in DOCKS else 'work'], first, join)
        if to in DOCKS:
            self.dock = len(self.sec); self._line(np.array(g['approach'][:2], float), np.array(g['work'][:2], float), math.radians(g['work'][2]))

    def _lanes(self, names, goal, first=None, join=False, wide=False, lead=()):
        """Forward along these lanes to the pose `goal`. wide: with another robot in tow. lead: points on free floor before the first one on a lane."""
        P = [*lead, *corners(names, goal[:2], first)]; P = [q for i, q in enumerate(P) if i in (0, len(P)-1) or abs(bend(P[i-1], q, P[i+1])) > .01] if len(lead) else P; p, r = rounded(wide_turn(P) if wide else P); w = np.arctan2(*np.diff(p, axis=0).T[::-1]); i0 = self._add(p, np.r_[w, math.radians(goal[2])], False, join); self.radii += r
        lanes = list(dict.fromkeys('.'.join(k.split('.')[:2]) for k in names if k.split('.')[0] in ROADS)); self.lanes.append(lanes)
        for ln in lanes:
            s, e = np.array(N[ln+'.start'], float), np.array(N[ln+'.end'], float); u, k = (e-s)/np.hypot(*(e-s)), HOLD
            while k <= np.hypot(*(e-s))-HOLD and not ln.startswith(('GATE', 'RP')):
                d = np.hypot(*(p-(e-k*u)).T); m = int(d.argmin()); k += QUEUE
                if d[m] < .03 and 0 < m < len(p)-1 and math.cos(w[m]-math.atan2(u[1], u[0])) > .99:
                    self.holds.add(i0+m)

    def _fetch(self, spot, closed, here=None):
        """To a broken robot, to the repair bay with it, and home. First the way for a robot that stands straight on a lane of a two-way road, as in Phase 5; if that does not fit, any other way."""
        kept = {k: v.copy() if isinstance(v, (list, set)) else v for k, v in self.__dict__.items()}
        try:
            self._ahead(spot, closed, here)
        except ValueError as e:
            self.__dict__ = kept
            try:
                self._anywhere(spot, closed, here)
            except ValueError as f:
                raise ValueError(f'{f} ({e})')

    def _anywhere(self, spot, closed, here=None):
        """The broken robot stands anywhere, turned any way. It can be pulled at its front or at its back, and the drawbar is a pin: the tower may point up to 45 degrees away from the line of the broken robot.
        The tower leaves its last lane on a straight line, turns on the spot, reverses straight to the hitch, pulls away forwards and bends into a lane that leads to the repair bay. Of all pairs of a way in and a way out that keep every rule, the cheapest."""
        self.spot = spot; _, x, y, yaw = spot[:4]; p = np.array([x, y]); stands = float(room(p[None], None)[0])
        if stands < BODY:
            raise ValueError(f'it cannot stand there: {stands:.2f} m from a solid')
        way = None; no = set()
        for lean in (0, .26, .52, .785):
            for side in (0, math.pi) if len(spot) == 4 else (math.pi,):           # it stalled: something nobody knows of may be in front of it
                for h in sorted({yaw+side+lean, yaw+side-lean}):
                    a = np.array([math.cos(yaw+side), math.sin(yaw+side)]); k = p+PIN*a+PIN*np.array([math.cos(h), math.sin(h)])
                    if room(k[None], None)[0] < FREE:
                        no.add('no room for the tower next to it'); continue
                    if (come := self._way_in(p, k, h, closed, here)) is None:
                        no.add('no way for the tower to back up to it'); continue
                    if (go := self._way_out(p, k, h, closed, min(FREE, stands)-.02, 8 if lean else 24)) is None:
                        no.add('no way to pull it out'); continue
                    if way is None or come[0]+3*go[0] < way[0]:                  # towing is three times as slow
                        way = come[0]+3*go[0], k, h, come, go
            if way:
                break
        else:
            raise ValueError(', '.join(sorted(no)))
        _, k, h, (_, names, o, q), (_, on, lead, c) = way; deg = math.degrees; face = lambda a, b: deg(math.atan2(*(b-a)[::-1])); near = np.hypot(*(q-o)) < .1; o = q if near else o; first = deg(h) if near else face(o, q)
        if here:
            self._lanes(names, (*o, first), here[:2], True)
        elif names:
            self._back(self.bay); self._lanes(names, (*o, first))
        else:
            self._back(self.bay); b = np.array(G[self.bay]['exit'][:2], float)
            if np.hypot(*(o-b)) > .1:
                self._line(b, o, math.radians(first))
        if not near:
            self._line(o, q, h)
        n = max(2, round(np.hypot(*(k-q))/STEP)+1); hitch = self._add(np.linspace(q, k, n), np.full(n, h), True)+n-1; drop = (PAD[0], PAD[1]+AXLES, PAD[2])
        self._lanes(on, drop, c, wide=True, lead=lead); at = self.sec[-1][1]; self._lanes(shortest('REPAIR.exit', self.bay+'.approach', closed)[1:], G[self.bay]['work'], drop[:2])
        line = hitch-round((np.hypot(*(k-q))+np.hypot(*(q-o)))/STEP)-2; self.holds = {z for z in self.holds if z < line or z > hitch}; self.slow = hitch+1, at; self._done(hitch, [(hitch, 'hitch'), (at, 'drop')])
        if off(p, G[self.bay]['work'], G[self.bay]['exit']) < APART and not here:
            raise ValueError('it stands in front of the bay of the tower')

    def _line(self, a, b, then):
        """Straight over free floor, then turned to `then`."""
        n = max(3, round(np.hypot(*(b-a))/STEP)+1); w = np.full(n, math.atan2(*(b-a)[::-1])); w[-1] = then; self._add(np.linspace(a, b, n), w, False)

    def _way_in(self, p, k, h, closed, here):
        """(metres, nodes, where the tower leaves the last of these lanes, where it turns and starts to reverse) or None."""
        u = np.array([math.cos(h), math.sin(h)]); shut = (*closed, *(ln for ln, (a, b) in LANES.items() if off(p, a, b) < APART), *(j for j in J if math.dist(J[j], p) < APART)); best = None; to = {}; start = np.array(G[self.bay]['exit'][:2], float); begin = onward(*here) if here else self.bay+'.exit'
        for d in (.8, 1.0, .6, 1.25, 1.5, 1.8, 2.2, 2.6, 3.0, REVERSE):
            q = k+d*u; leg = np.linspace(k, q, 12)
            if room(leg, None).min() < FREE:                                     # behind the first solid there is nothing
                if d > .8:
                    break
                continue
            if math.dist(q, p) < APART or best and best[0] < d:
                continue
            ways = [('', 0.0, np.array([q[0]+e, start[1]])) for e in (0, .7, -.7, 1.4, -1.4)] if not here and q[1] < 6 else []
            for ln, ax, ay, ux, uy, n in RAILS:
                if ln not in shut and not ln.startswith('RP') and abs((q[0]-ax)*uy-(q[1]-ay)*ux) < 5:
                    s = (q[0]-ax)*ux+(q[1]-ay)*uy; ways += [(ln, z, np.array([ax+z*ux, ay+z*uy])) for e in (0, .5, -.5, 1, -1, 2, -2) if .1 <= (z := s+e) <= n+1.3]
            for ln, z, o in sorted(ways, key=lambda w: math.dist(w[2], q)):
                far = math.dist(o, q); leg = np.linspace(o, q, max(2, round(far/.1)+1)); full = np.r_[np.linspace(start, o, 40), leg] if not ln else leg
                if best and best[0] < d+far or far > 5 or room(full, self.bay).min() < FREE or off(p, o, q) < APART or not ln and off(p, start, o) < APART or far >= .1 and against(leg):
                    continue
                names = []; long = math.dist(start, o)
                if ln:
                    at = np.array(N[ln+'.start'], float); v = lane_dir(ln+'.x'); before = lambda t: (np.array(N[t], float)-at)@v < z-.05
                    if here and lane_at(*here, 1.5) == ln and (np.array(here[:2])-at)@v > z-.3:
                        continue
                    if ln not in to:
                        try:
                            to[ln] = shortest(begin, ln+'.end', shut)
                        except ValueError:
                            to[ln] = []
                    names = to[ln]
                    names = [t for t in names if not t.startswith(ln+'.') or before(t)]
                    if not names:
                        continue
                    P = corners(names, o, here[:2] if here else None); long = sum(math.dist(*c) for c in zip(P, P[1:]))
                    if min(off(p, *c) for c in zip(P, P[1:])) < APART or len(P) > 2 and max(abs(bend(*c)) for c in zip(P, P[1:], P[2:])) > 1.8 or against(np.concatenate([np.linspace(a, b, max(2, round(math.dist(a, b)/.1)), endpoint=False) for a, b in zip(P, P[1:])]+[P[-1][None]])):
                        continue
                if (best is None or long+far+3*d < best[0]) and (not names or min(rounded(P)[1], default=1) > .3):
                    best = long+far+3*d, names, o, q
        return best

    def _way_out(self, p, k, h, closed, need, most):
        """(metres, nodes, points before the first lane, where it joins this lane) or None: the shortest way for two coupled robots, of all with at most two bends before the lane."""
        u = np.array([math.cos(h), math.sin(h)]); found = []; way = {}
        for ln, ax, ay, ux, uy, n in RAILS:
            if ln.startswith('GATE') or max(ax-k[0], ax-k[0]+n*ux, key=abs) > 40:
                continue
            v = np.array([ux, uy]); a = np.array([ax, ay]); side = u[0]*uy-u[1]*ux; s0 = (k-a)@v; beside = float((k-a)@np.array([-uy, ux]))
            if u@v > .996 and abs(beside) < .06 and -1.4 < s0 < n:               # already on this lane
                found.append((0.0, ln, s0, []))
            if abs(side) > .17 and u@v > -.6:                                    # straight ahead into the lane
                t = ((a-k)[0]*uy-(a-k)[1]*ux)/side; s = (k+t*u-a)@v
                if .3 < t < 6 and -1.4 < s < n:
                    found.append((t, ln, s, [k]))
            if abs(beside) < 5 and -5 < s0 < n+5:
                for t in (.4, .8, 1.3, 2.0, 2.8):
                    m = k+t*u
                    for s in np.arange(-1.2, n, .6):
                        w = a+s*v-m; f = math.hypot(*w)
                        if .6 < f < 5 and u@w > -.2*f and v@w > -.2*f:
                            found.append((t+f+.5, ln, float(s), [k, m]))
        for f in list(found):
            ln, s = f[1:3]; a = np.array(LANES[ln][0]); v = lane_dir(ln+'.x'); c = a+s*v
            if ln not in way:
                try:
                    names = shortest(ln+'.start', 'REPAIR.approach', closed); way[ln] = names, sum(math.dist(N[a], N[b]) for a, b in zip(names, names[1:]))
                except ValueError:
                    way[ln] = None
        found = sorted(((f+way[ln][1]-s, ln, s, lead) for f, ln, s, lead in found if way[ln]), key=lambda f: (round(f[0], 3), f[1], f[2])); tried = 0
        if found:                                                                # the straight lines first, all at once: cheap
            line = np.array([np.r_[np.linspace(lead[0], (*lead, LANES[ln][0]+s*lane_dir(ln+'.x'))[1], 5), np.linspace((*lead, LANES[ln][0]+s*lane_dir(ln+'.x'))[1], LANES[ln][0]+s*lane_dir(ln+'.x'), 9)] if lead else np.repeat(k[None], 14, 0) for _, ln, s, lead in found]); fine = room(line.reshape(-1, 2), None).reshape(len(found), -1).min(1) > .3; found = [f for f, ok in zip(found, fine) if ok]
        for long, ln, s, lead in found:
            v = lane_dir(ln+'.x'); a = LANES[ln][0]; c = a+s*v; names = [t for t in way[ln][0] if not t.startswith(ln+'.') or (np.array(N[t], float)-a)@v > s+.02]
            if (tried := tried+1) > most:
                break
            P = [*lead, *corners(names, (PAD[0], PAD[1]+AXLES), c)] if names else []; P = [q for i, q in enumerate(P) if i in (0, len(P)-1) or abs(bend(P[i-1], q, P[i+1])) > .01]
            if len(P) < 2 or max(abs(bend(*P[i-1:i+2])) for i in range(1, len(P)-1)) > 2.2 if len(P) > 2 else not P:
                continue
            t = rounded(wide_turn(P))[0]
            if room(t[:120], None).min() < FREE or against(t[:120]):             # what does not fit does not fit in the first 6 m
                continue
            w = np.arctan2(*np.diff(t, axis=0).T[::-1]); w = np.r_[w, w[-1]]; v = trail(t, w, p)
            if abs(math.remainder(w[0]-h, 2*math.pi)) < .1 and np.hypot(*(v-t).T).min() >= AXLES_MIN and math.dist(v[-1], PAD[:2]) < .05 and room(t, None).min() >= FREE and room(v, None).min() >= need and not against(t) and not against(v):
                return long, names, lead, c
        return None

    def _ahead(self, spot, closed, here=None):
        """From the bay, or from the pose `here` on a lane: the tower comes along the opposite lane, stops ahead of the broken robot, turns, crosses over, turns until it points the same way as the broken robot,
        and reverses the last bit until the hitch points meet. Then to the repair bay and home. Raises ValueError if there is no way or no room."""
        bay = self.bay; self.spot = spot; _, x, y, yaw = spot[:4]; w = round(yaw/(math.pi/2))*math.pi/2; u = np.array([math.cos(w), math.sin(w)]).round(9); own = lane_at(x, y, w, 1.5); p = np.array([x, y])
        if own is None or abs((yaw-w+math.pi) % (2*math.pi)-math.pi) > .12:
            raise ValueError('not straight on a lane')
        other = own[:-1]+{'F': 'R', 'R': 'F'}[own[-1]]
        if other not in LANES:
            raise ValueError(f'{own[:-2]} is one-way: nobody can get in front of the robot without driving the wrong way')
        a, b = LANES[own]; p = a+((p-a)@u)*u; c, d = LANES[other]; k = p+u*AXLES; self.own, self.other = own, other
        for ahead in (1.5, 1.4, 1.3, 1.2, 1.1, 1.65, 1.8, 2.0, 2.2, 2.4, 2.6):                      # where the tower crosses, in metres ahead of the broken robot: 1.1 m between centres leaves 0.53 m between bodies
            q = p+u*ahead; o = c+((q-c)@-u)*-u; here_ = (o-c)@-u
            if 0.1 <= here_ <= (d-c)@-u-.1:
                break
        else:
            raise ValueError(f'no room in front of the robot on {own}')
        yard = own.startswith('APR') and not here                                  # from a bay to a place in the yard no lane leads there the right way round
        r = ROADS[own[:-2]]; mouth = r['from' if own[-1] == 'F' else 'to']; near = (p-a)@u < 1.3        # standing in or close to the junction behind it: nobody can pass through there either
        way = [] if yard else shortest(onward(*here) if here else bay+'.exit', other+'.end', (*closed, own, *[mouth]*near)); s = lambda n: (np.array(N[n], float)-c)@-u; way = [n for n in way if not n.startswith(other+'.') or s(n) < here_-.05]
        if here:
            if not way or lane_at(*here, 1.5) == other and (np.array(here[:2])-c)@-u > here_-.3:
                raise ValueError('already past the place where the tower has to turn')
            self._lanes(way, (*o, math.degrees(w)+180), here[:2], True)
        elif yard:                                                               # along the free strip in front of the bays, 0.95 m from the nearest lane, then straight across
            self._back(bay); o = np.array(G[bay]['exit'][:2], float); e = np.array([q[0], o[1]])
            if abs(e[0]-o[0]) > .3:
                n = round(abs(e[0]-o[0])/STEP)+1; turn = np.full(n, 0.0 if e[0] > o[0] else math.pi); turn[-1] = math.pi/2; self._add(np.linspace(o, e, n), turn, False); o = e
        else:
            self._back(bay); self._lanes(way, (*o, math.degrees(w)+180))
        n = round(np.hypot(*(q-o))/STEP)+1; v = math.atan2(*(q-o)[::-1]); turn = np.full(n, v); turn[-1] = w; self._add(np.linspace(o, q, n), turn, False)
        n = round(np.hypot(*(k-q))/STEP)+1; hitch = self._add(np.linspace(q, k, n), np.full(n, w), True)+n-1; drop = (PAD[0], PAD[1]+AXLES, PAD[2]); on = shortest(onward(*k, w), 'REPAIR.approach', closed)
        self._lanes(on, drop, k, wide=True); at = self.sec[-1][1]; self._lanes(shortest('REPAIR.exit', bay+'.approach', closed)[1:], G[bay]['work'], drop[:2]); self.holds = {x for x in self.holds if not hitch-1.6/STEP < x < hitch or x > hitch}; self.slow = hitch+1, at; self._done(hitch, [(hitch, 'hitch'), (at, 'drop')])
        if (past := float(np.hypot(*(self.xy[:hitch-round(.8/STEP)]-np.array([x, y])).T).min())) < APART:      # before it reverses the last bit to the hitch
            raise ValueError(f'the way in front of the robot leads past it at {past:.2f} m')
        if (low := towed(self)) < AXLES_MIN:
            raise ValueError(f'a turn on the way to the repair bay is too tight for towing: {low:.2f} m between the axles')

    def _done(self, station, stops=None):
        self.xy, self.yaw = np.concatenate(self._xy), np.concatenate(self._yaw); del self._xy, self._yaw; self.last = len(self.xy)-1; self.station = self.last if station is None else station
        self.stops = [(self.station, 'serve')]*(station is not None) if stops is None else stops; self.holds = sorted(self.holds | {self.station, self.last} | {s for s, _ in self.stops})
        self.gates = np.array([gate_at(*p) or '' for p in self.xy]); self.length = float(np.hypot(*np.diff(self.xy, axis=0).T).sum())
        self.t, self.e = tables(self); self.to_station = float(np.hypot(*np.diff(self.xy[:self.station+1], axis=0).T).sum())


def onward(x, y, yaw):
    """The next node ahead on the lane at this pose."""
    ln = lane_at(x, y, yaw, 1.5)
    if ln is None:
        raise ValueError('not on a lane')
    a, b = LANES[ln]; u = (b-a)/np.hypot(*(b-a)); s = lambda p: (np.array(p, float)-a)@u; here = s((x, y)); return min((k for k in N if k.startswith(ln+'.') and s(N[k]) > here+.02), key=lambda k: (s(N[k]), not k.endswith('.approach'), k.endswith('.end')), default=ln+'.end')

def bay_retreat(old, h, closed):
    """Return sections for a tower turning back in its own short, off-lane bay spur.
    The outward path is retraced, not a shortcut across the apron. No contact, gate,
    wrong-way lane, or visit to another bay/junction closed by the hub is permitted.
    Sensed obstacles and current floor reservations are checked by the callers as for every cut."""
    # A home reroute may have been accepted from a reserved future sample
    # before the next tile report shortens the robot's actual safe stop. Such a
    # Cut has no hitch stops or tow spot, but it still contains the original
    # outbound bay spur. Recover that *unchanged* provenance, never follow or
    # reverse a newly generated section or a post-hitch segment.
    origin = old
    if not old.spot or not old.stops:
        while isinstance(origin, Cut):
            parent, cut_at, _, _ = origin.key
            if h > cut_at:
                return None
            origin = route(*parent)
            if origin is None:
                return None
        if not isinstance(origin, Tow) or not np.array_equal(old.xy[:h+1], origin.xy[:h+1]) or not np.array_equal(old.yaw[:h+1], origin.yaw[:h+1]):
            return None
    if not origin.spot or not origin.stops or h >= origin.stops[0][0] or len(old.sec) < 2:
        return None
    dock = np.array(G[old.bay]['work'][:2]); mouth = np.array(G[old.bay]['exit'][:2])
    if not np.allclose(old.xy[0], dock) or not old.sec[0][2] or h > old.sec[1][1]:
        return None
    prefix = old.xy[:h+1]; u = mouth-dock; depth = np.linalg.norm(u); u = u/depth
    along = (prefix-dock)@u; across = (prefix-dock)@np.array([-u[1],u[0]])
    # Remain within this charger's entry corridor; at most 1 m into the apron.
    if min(along) < -.01 or max(along) > depth+1 or max(abs(across)) > BODY:
        return None
    if np.any(old.gates[:h+1] != '') or against(prefix[::-1]) or min(room(prefix, old.bay)) < FREE:
        return None
    if closed and any(place(*p) in closed or movement(old,i) in closed for i,p in enumerate(prefix)):
        return None
    # Separate sections let the native controller stop and turn in place before
    # following the safe spur forwards. The original turn at the bay mouth remains.
    return [old.xy[a:min(h,b)+1][::-1] for a,b,_ in reversed(old.sec[:2]) if min(h,b)>a]


class Cut(Route):
    """The old route up to sample h (a hold line on a lane, or the station pad) and from there another way. goal 'home': straight home. goal 'station': the same station around closed lanes, then home.
    goal = name of a station or 'REPAIR' (new in Phase 6.1): shelter there, off the lanes; the rest leads home from there, for the time when the battery allows it. If no open road leads home from the shelter, that rest is a road that is closed now.
    goal 'LOAD:' and a station (new in Phase 8): only from the pad of the first station. Its stops are both pads: (first, 'serve'), (second, 'place').
    Everything up to h keeps its number, so position, reserved floor and hold lines stay valid while the robot drives on."""

    def __init__(self, old, h, goal, closed=()):
        self._new(old.bay, old.station_id, (old.key, h, goal, tuple(closed))); served = h >= old.station; home = old.bay
        for a, b, back in old.sec:
            if a <= h:
                self._add(old.xy[a:min(b, h)+1], old.yaw[a:min(b, h)+1], back)
        self.holds = {x for x in old.holds if x <= h}; p = (*map(float, old.xy[h]), float(old.yaw[h])); go = lambda to, start=None: self._pad(shortest(start or onward(*p), to+'.approach', closed), to, p[:2], True); self.dock = old.dock if 0 <= old.dock and old.sec[old.dock][0] < h else -1
        pad = h == old.station and bool(old.stops)                               # stands on a station pad or in the repair bay, not on a lane
        def off(a, to, closed):                                                  # from the pad of a to the pad of `to`; the repair bay is left forwards
            names = shortest(a+'.exit', to+'.approach', closed); a == 'REPAIR' or self._back(a); self._lanes(names, G[to]['work'])
        placing = bool(old.stops) and old.stops[-1][1] == 'place'; before = [s for s in old.stops if s[0] <= h]
        if goal.startswith('LOAD:'):
            to = goal[5:]
            if not pad or placing or to not in G or pad_of(to) == pad_of(old.station_id):
                raise ValueError('a load is only brought from the pad where it was taken to another one')
            self._back(old.station_id); self._pad(shortest(old.station_id+'.exit', to+'.approach', closed), to); at = self.sec[-1][1]; off(to, home, closed); self.station_id = to; return self._done(at, before+[(at, 'place')])      # shortcut: Route.dock names one docking section, the last one, so the forecast of a trip with two dockings lacks the plan_s of the first. Upgrade it if native runs come home lower than forecast
        if goal in G:
            if goal == old.station_id and pad:
                raise ValueError('already there')
            off(old.station_id, goal, closed) if pad else go(goal); self.station_id = goal; self.shelter = at = self.sec[-1][1]
            try:
                off(goal, home, closed)
            except ValueError:
                off(goal, home, ())
            return self._done(at, [s for s in old.stops if s[0] <= h]+[(at, 'shelter')])
        if pad:
            off(old.station_id, home, closed)
        elif goal == 'home' or served:
            try:
                start = onward(*p)
            except ValueError:
                retreat = bay_retreat(old, h, closed) if goal == 'home' and not served else None
                if not retreat:
                    raise
                for points in retreat:
                    yw = np.arctan2(*np.diff(points, axis=0).T[::-1])
                    self._add(points, np.r_[yw, yw[-1]], False)
                return self._done(None)
            go(home, start)
        elif old.spot:                                                           # a tower that has not hitched yet still has to turn, cross over and reverse to the broken robot
            return self._fetch(old.spot, closed, p)
        else:
            go(old.station_id); at = self.sec[-1][1]; self._back(old.station_id); self._lanes(shortest(old.station_id+'.exit', home+'.approach', closed), G[home]['work']); return self._done(at, before+[(at, 'place')] if placing else None)
        self._done(old.station if served and old.stops else None, before if served and placing else None)


class Leave(Route):
    """From the repair bay home."""

    def __init__(self, bay, closed=()):
        self._new(bay, None, (bay, 'REPAIR', tuple(closed))); self._lanes(shortest('REPAIR.exit', bay+'.approach', closed), G[bay]['work']); self._done(None)


class Tow(Route):
    """To a broken robot, to the repair bay with it, and home."""

    def __init__(self, bay, spot, closed=()):
        self._new(bay, 'REPAIR', (bay, spot, tuple(closed))); self._fetch(spot, closed)


class Parked:
    """A robot standing in its own bay, or anywhere else: a route of a single place."""
    slow = -1, -1; shelter = spot = None; dock = -1

    def __init__(self, bay, at=()):
        p = at or G[bay]['work']; self.bay, self.station_id, self.key = bay, None, (bay, None, tuple(at)); self.stops = []; self.xy = np.array([p[:2]]*2, float); self.yaw = np.radians([p[2]]*2); self.gates = np.array(['', '']); self.sec, self.holds, self.station, self.last = [], [0], 0, 0


def profile(xy, back, top=None):
    """Planned speed at every sample of one section, from standstill to standstill: the speed profile of src/fleet_control/include/fleet_control/path.hpp in Python."""
    top, a_max, w_max, al = top or (.2 if back else .6), .4, .85, .8; ds = np.maximum(np.hypot(*np.diff(xy, axis=0).T), 1e-4); s = np.r_[0, np.cumsum(ds)]; mid = (s[1:]+s[:-1])/2; th = np.unwrap(np.arctan2(*np.diff(xy, axis=0).T[::-1]))

    def kappa(q):
        a, b = np.maximum(q-.15, mid[0]), np.minimum(q+.15, mid[-1]); return np.where(b-a < .04, 0, (np.interp(b, mid, th)-np.interp(a, mid, th))/np.maximum(b-a, 1e-9))
    k0, k1, k = kappa(s-.1), kappa(s+.1), np.maximum(abs(kappa(s)), 1e-6); dk = np.maximum(abs(k1-k0)/.2, 1e-6)
    cap = np.where(k*1.2 > 1, np.maximum(min(.25, top), top/(k*1.2)), top); cap = np.minimum(np.minimum(cap, w_max/k), np.maximum(.15, np.sqrt(al/dk))); g = (abs(k1)-abs(k0))/.2*cap**2
    up, down = (np.clip((al+f*g)/k, .05, a_max) for f in (-1, 1)); cap[0] = cap[-1] = 0
    for i in range(len(s)-2, -1, -1):
        cap[i] = min(cap[i], math.sqrt(cap[i+1]**2+2*down[i]*ds[i]))
    for i in range(len(s)-1):
        cap[i+1] = min(cap[i+1], math.sqrt(cap[i]**2+2*up[i]*ds[i]))
    return cap, ds


def tables(r):
    """Seconds and joules from the bay to every sample of the route, without waiting and without service at the station. Energy: the proxy of metrics.py."""
    from metrics import C_ROLL, EFFICIENCY, MASS, P_IDLE
    T, E, t, e = np.zeros(len(r.xy)), np.zeros(len(r.xy)), 0.0, 0.0
    for n, (a, b, back) in enumerate(r.sec):
        # A cut can coincide exactly with the start of a section. Preserve this
        # shared-position sample (the reservation refers to it), but no motion.
        if a == b:
            T[a], E[a] = t, e
            continue
        tow = a == r.slow[0]; load = MASS*(1+tow); v, ds = profile(r.xy[a:b+1], back, TOW_SPEED*tow); dt = 2*ds/np.maximum(v[1:]+v[:-1], .1); th = 0 if back else abs((r.yaw[a]-r.yaw[a-1]+math.pi) % (2*math.pi)-math.pi)
        t += th/.7+.7/.8 if th > .6 else 0; T[a:b+1] = t+np.r_[0, np.cumsum(dt)]+(np.linspace(0, DOCK['plan_s'], b-a+1) if n == r.dock else 0); E[a:b+1] = e+np.r_[0, np.cumsum(C_ROLL*load*9.81*ds+np.maximum(0, np.diff(load*v**2/2)))]/EFFICIENCY; t, e = T[b], E[b]
    return T, E+P_IDLE*T


CACHE = os.path.join(ROOT, 'maps', 'routes.pkl'); STAMP = hashlib.sha256(b''.join(open(f, 'rb').read() for f in (os.path.abspath(__file__), L.__file__, V.p('worlds', 'warehouse.world'), os.path.join(ROOT, 'scripts', 'metrics.py')))).hexdigest()


@functools.lru_cache(None)
def _stored():
    kept = pickle.load(open(CACHE, 'rb')) if os.path.exists(CACHE) else {}; return kept.get('routes', {}) if kept.get('stamp') == STAMP else {}


def keyed(k):
    """A route key as it comes out of a JSON message, made of tuples again."""
    return tuple(map(keyed, k)) if isinstance(k, (list, tuple)) else k


@functools.lru_cache(4000)
def refusal(bay, spot, closed=()):
    """Why a robot at this spot cannot be fetched."""
    try:
        Tow(bay, spot, closed); return ''
    except ValueError as e:
        return str(e)


@functools.lru_cache(3000)
def route(bay, station, *rest):
    """The route with this key, or None if there is no such way. (bay, station, closed): bay, station and back. (old key, sample, 'home', 'station' or a shelter, closed): cut.
    (bay, ('TOW', x, y, yaw), closed): recovery of a broken robot. (bay, 'REPAIR', closed): from the repair bay home. (bay, None, ()): stands in its bay. (bay, None, (x, y, degrees)): stands there."""
    if station is None:
        return Parked(bay, *rest)
    closed = rest[-1] if rest else ()
    if (bay, station) in _stored() and not closed and len(rest) < 2:
        return _stored()[bay, station]
    try:
        if len(rest) == 2:
            old = route(*bay); return Cut(old, station, *rest)
        return Tow(bay, station, closed) if isinstance(station, tuple) else Leave(bay, closed) if station == 'REPAIR' else Route(bay, station, closed)
    except ValueError:
        return None


if __name__ == '__main__':
    import routes as M                                          # so that the stored routes belong to the module, not to this script
    import validate as V
    boxes = [b for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if b[0] != 'FLOOR']; low = []; rad = []; sharp = []; n = 0; keep = {}
    for c in [k['id'] for k in D['chargers']]:
        own = [b for b in boxes if b[0] != c]
        for s in [k['id'] for k in D['stations']]:
            r = keep[c, s] = M.Route(c, s); n += 1; m, o = V.clearance(r.xy, own); rad.append((round(min(r.radii), 2), c, s)); low.append((round(m, 3), o, c, s))
            assert all(any(a <= h <= b and not back for a, b, back in r.sec) and not r.gates[h] for h in r.holds), 'a hold line lies in a gate or in a reverse move'
            for a, b, back in r.sec:
                if not back:
                    t = np.unwrap(r.yaw[a:b]); sharp += [(c, s, i) for i in np.nonzero(abs(np.diff(t)) > .35)[0]]
                    for i in range(a, b, 4):                       # one-way aisles are only entered in their own direction
                        for q in ('A1S', 'A1N', 'A2S', 'A2N', 'A3S', 'A3N', 'A4S', 'A4N'):
                            f, g = J[ROADS[q]['from']], J[ROADS[q]['to']]
                            if abs(r.xy[i, 0]-f[0]) < .3 and min(f[1], g[1])+1.6 < r.xy[i, 1] < max(f[1], g[1])-1.6:
                                assert math.sin(r.yaw[i])*(g[1]-f[1]) > -.05, f'wrong way in {q}'
    for s in DOCKS:                                              # the same path as to the pad under its old name, and the last straight points at the load all the way
        a, b = M.Route('CHG-01', s), M.Route('CHG-01', pad_of(s)); i, j, _ = a.sec[a.dock]; out = a.xy[:a.station+1]
        assert j == a.station and np.ptp(np.unwrap(a.yaw[i:j+1])) < .01 and max(np.hypot(*(b.xy[:b.station+1]-q).T).min() for q in out) < .03 and M.V.clearance(out, [x for x in boxes if x[0] != 'CHG-01'])[0] >= .6, s
    assert not sharp and min(low)[0] >= .6; pickle.dump({'stamp': STAMP, 'routes': keep}, open(CACHE, 'wb'))
    print(f'{n} missions planned out and back; closest any path comes to a solid (own pedestal aside): {min(low)[0]} m at {min(low)[1]}; tightest arc radius {min(rad)[0]} m; no wrong-way samples')
