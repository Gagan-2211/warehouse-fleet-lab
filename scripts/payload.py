#!/usr/bin/env python3
"""New in Phase 8: real loads. Without ROS, used by the hub, the robots, the point robots, the audit and the scorer.
Book: the hub's record of where every load is. Handling: one robot taking or setting down a load, step by step, from the readings of its own fork, its deck and the rails of the place.
PointRig: fork, deck and rails for point robots, rules only, no physics. ledger(): checks the moves of all loads from the raw log. judge(): the scorer's view, from true poses.
A load changes hands only when the sensors have confirmed it. Nothing here ever creates a joint, sets a pose or shows a robot a true position."""
import csv
import math
import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); PAY = yaml.safe_load(open(ROOT+'/config/payload.yaml')); PLACES, CHECK, FORK, LIMIT = PAY['places'], PAY['checks'], PAY['fork'], PAY['limits']; REACH, LOW, HIGH = FORK['reach'], FORK['low'], FORK['high']
MODULE_KG = PAY['deck']['kg']+FORK['carriage_kg']+FORK['stages']*FORK['stage_kg']+4*FORK['support']['mass_kg']; AGAIN = ('FORK', 'NOT LIFTED', 'NOT RELEASED', 'CROOKED')      # failures worth a second try on the same trip


def rail_topic(place):
    """ROS transport token only; business identifiers and physical station names are unchanged."""
    assert place in PLACES, place
    return '/rails/' + place.replace('-', '_')


def aside(along, side, turn):
    """(how far the fork would be off sideways, along) at the load, for a robot that stands `along` and `side` metres and `turn` radians off its pad."""
    return abs(side+REACH*math.sin(turn)), abs(along)+REACH*(1-math.cos(turn))


class Book:
    """Where every load is: a place, a robot, or None if nobody knows. Every move needs the number of the last one (token), so an old or repeated message moves nothing."""

    def __init__(self, loads):
        self.at = dict(loads); self.token = dict.fromkeys(self.at, 0)
        assert len(set(self.at.values())) == len(self.at), 'two loads on one pair of rails'

    def _move(self, load, token, was, to):
        why = f'unknown load {load}' if load not in self.at else f'old token {token}, the books are at {self.token[load]}' if token != self.token[load] else f'{load} is at {self.at[load]}, not at {was}' if self.at[load] != was else f'{to} already holds {self.on(to)}' if to is not None and self.on(to) else ''
        if not why:
            self.at[load] = to; self.token[load] += 1
        return why

    def on(self, where):
        """The load at this place or on this robot, else None."""
        return next((x for x, p in self.at.items() if p == where), None)

    def take(self, load, robot, place, token):
        return self._move(load, token, place, robot)

    def put(self, load, robot, place, token):
        return self._move(load, token, robot, place)

    def lose(self, load):
        if load in self.at:
            self.at[load] = None; self.token[load] += 1


class Handling:
    """what: 'take' or 'set'. order(slide, lift) goes to the fork's drives and is repeated ten times a second; without it the fork holds still. off: (sideways, along, degrees) by which the robot believes it is off.
    step() returns None while it is under way, then a dictionary: ok, code, why, aboard (is the load on the deck?), stowed (may the robot drive?), kg, seconds."""

    TAKE = ('look', None), ('out', (REACH, LOW)), ('up', (REACH, HIGH)), ('weigh', (REACH, HIGH)), ('in', (0.0, HIGH)), ('down', (0.0, LOW)), ('rest', (0.0, LOW))
    SET = ('look', None), ('up', (0.0, HIGH)), ('weigh', (0.0, HIGH)), ('out', (REACH, HIGH)), ('down', (REACH, LOW)), ('free', (REACH, LOW)), ('in', (0.0, LOW)), ('rest', (0.0, LOW))
    BACK = {('take', 'look'): (), ('take', 'out'): ((0.0, LOW),), ('take', 'up'): ((REACH, LOW), (0.0, LOW)), ('take', 'weigh'): ((REACH, LOW), (0.0, LOW)), ('take', 'in'): ((REACH, HIGH), (REACH, LOW), (0.0, LOW)),
            ('take', 'down'): ((0.0, HIGH), (REACH, HIGH), (REACH, LOW), (0.0, LOW)), ('take', 'rest'): ((0.0, HIGH), (REACH, HIGH), (REACH, LOW), (0.0, LOW)), ('set', 'look'): (), ('set', 'up'): ((0.0, LOW),), ('set', 'weigh'): ((0.0, LOW),),
            ('set', 'out'): ((0.0, HIGH), (0.0, LOW)), ('set', 'down'): ((REACH, HIGH), (0.0, HIGH), (0.0, LOW)), ('set', 'free'): ((REACH, HIGH), (0.0, HIGH), (0.0, LOW)), ('set', 'in'): (), ('set', 'rest'): ()}      # the way back after a failure: the load ends where it came from

    def __init__(self, what, order, off, t):
        self.what, self.order, self.off, self.t0 = what, order, off, t; self.steps = list(self.TAKE if what == 'take' else self.SET); self.n = 0; self.since = t; self.good = None; self.kg = None; self.failed = None; self.longer = False

    name = property(lambda self: self.steps[self.n][0])

    def step(self, t, fork, rails):
        """fork: {t, slide, lift, load_N, left, right} with the time it was received; rails: {t, left, right}. None = never heard of."""
        goal = self.steps[self.n][1]
        fresh = bool(fork and rails and t-fork['t'] <= CHECK['silent_s'] and t-rails['t'] <= CHECK['silent_s'])
        taking_up = not self.failed and self.what == 'take' and self.name in ('up', 'weigh')
        # Weight is already available while raising the fork. Waiting for full height
        # can overload the support moment and stall before the weigh step. Use exactly
        # the existing measured-force rating and existing safe lower-then-retract path.
        # The handler's force estimate is already filtered; no debounce delays a true overload.
        if taking_up and fresh and fork['load_N'] > CHECK['rated_kg']*9.81:
            self.kg = round(fork['load_N']/9.81, 2)
            self.failed = ('TOO HEAVY', f'measured {self.kg} kg while raising, at most {CHECK["rated_kg"]}')
            self.steps = [('back', g) for g in self.BACK[self.what, self.name]]
            self.n = 0; self.since = t; self.good = None
            self.order(*self.steps[0][1])
            return None
        # Do not keep refreshing an upward command in the absence of fresh force/rail
        # feedback. The existing motor's stale-command hold and NO READING path remain.
        if goal and (not taking_up or fresh):
            self.order(*goal)
        if not fresh:
            self.good = None; return self.end(t, fork, False, 'NO READING', 'no reading from the fork or the rails') if t-self.since > CHECK['step_s'] else None
        there = not goal or abs(fork['slide']-goal[0]) <= FORK['done_m'] and abs(fork['lift']-goal[1]) <= FORK['done_m'] and (goal != (0.0, LOW) or fork.get('support_stowed', False)); code, why = self.see(fork, rails) if there else ('FORK', f"fork at {fork['slide']:.2f} m, lift {fork['lift']:.3f} m, not at {goal}")
        if not code:
            self.good = self.good or t
            if t-self.good < (CHECK['settle_s'] if self.name in ('look', 'weigh', 'free', 'rest') else 0.0):
                return None
            self.n += 1; self.since, self.good = t, None
            return self.end(t, fork, not self.failed, *(self.failed or ('', ''))) if self.n == len(self.steps) else None
        self.good = None; patience = 2*CHECK['settle_s'] if there else CHECK['step_s']
        if t-self.since <= patience:
            return None
        if self.failed:                                                          # the way back does not work either
            return self.end(t, fork, False, self.failed[0], f'{self.failed[1]}; then {why}')
        if self.what == 'set' and self.name == 'in' and not self.longer:             # the load is off the fork: there is no way back, only more time to come in
            self.longer = True; self.since = t; return None
        self.failed = code, why; self.steps = [('back', g) for g in self.BACK[self.what, self.name]]; self.n = 0; self.since = t
        return None if self.steps else self.end(t, fork, False, code, why)

    def see(self, fork, rails):
        """What is wrong at the end of this step: (code, reason), or ('', '')."""
        n, take = self.name, self.what == 'take'; deck, rest, N = fork['left']+fork['right'], rails['left']+rails['right'], fork['load_N']; free = N < CHECK['off_N']
        if n == 'look':
            side, along, deg = self.off
            if side > CHECK['aside_m'] or along > CHECK['along_m'] or abs(deg) > CHECK['heading_deg']:
                return 'NOT ALIGNED', f'the fork would be {side:.3f} m off sideways and {along:.3f} m along, heading {abs(deg):.1f} degrees off'
            if fork['slide'] > FORK['stowed_m'] or fork['lift'] > FORK['done_m'] or not fork.get('support_stowed', False):
                return 'FORK', 'the fork or parking shoes are not safely stowed'
            if take:
                return ('DECK TAKEN', 'there is something on the deck already') if deck else ('MISSING', 'nothing on the rails') if not rest else ('MISPLACED', 'the load rests on one rail only') if rest < 2 else ('', '')
            return ('LOAD GONE', 'the load is not on the deck any more') if deck < 2 else ('OCCUPIED', 'something is on the rails already') if rest else ('', '')
        if n == 'weigh':
            self.kg = round(N/9.81, 2)
            if N < CHECK['min_N']:
                return 'NOT LIFTED', f'only {N:.0f} N on the fork'
            if N > CHECK['rated_kg']*9.81:
                return 'TOO HEAVY', f"{self.kg} kg, at most {CHECK['rated_kg']}"
            return ('NOT LIFTED', 'the load still touches what it stood on') if (rest if take else deck) else ('', '')
        if n == 'free':
            return ('NOT RELEASED', f'{N:.0f} N still on the fork') if not free else ('CROOKED', 'the load rests on one rail only') if rest < 2 else ('', '')
        if n == 'rest':
            return (('CROOKED', 'the load does not rest on both rails of the deck') if deck < 2 or not free else ('', '')) if take else ('NOT RELEASED', 'the load is not on the rails, or something is on the deck') if deck or rest < 2 else ('', '')
        return '', ''

    def end(self, t, fork, ok, code, why):
        stowed = bool(fork) and t-fork['t'] <= CHECK['silent_s'] and fork['slide'] <= FORK['stowed_m'] and fork['lift'] <= FORK['done_m'] and fork.get('support_stowed', False)
        return {'ok': ok, 'code': code, 'why': why, 'aboard': bool(fork) and fork['left']+fork['right'] == 2, 'part': bool(fork) and fork['left']+fork['right'] == 1, 'stowed': stowed, 'kg': self.kg, 'seconds': round(t-self.t0, 1)}


class PointRig:
    """Fork, deck and rails of one point robot. A load is at a place, on the fork or on the deck; there is no weight, friction or tilting, so this proves the order of the steps and nothing about the mechanism.
    faults: jam_out m, jam_down: the first `times` movements out or down on the rails stop there; shove_s: the load falls off so long after it was taken."""

    def __init__(self, k, loads, faults=None):
        self.k, self.f = k, dict(faults or {}); self.left = self.f.get('times', 1); self.at = {x: None if v.get('missing') else v['at'] for x, v in loads.items()}; self.kg = {x: v.get('kg', PAY['load']['kg']) for x, v in loads.items()}; self.half = {x for x, v in loads.items() if abs(v.get('off', (0, 0, 0))[1]) > PAY['load']['size'][1]/2-PAY['rails']['y']+PAY['rails']['width']/2}
        self.slide = self.lift = 0.0; self.goal = (0.0, 0.0); self.heard = -9.0; self.place = None; self.since = None; self.jam = False

    def order(self, slide, lift, t):
        if slide > .1 and self.goal[0] <= .1 or lift < self.goal[1] and self.slide > .1:      # a new movement out or down: the fault counts once for each
            self.jam = self.left > 0 and ('jam_out' in self.f if slide > .1 and self.goal[0] <= .1 else 'jam_down' in self.f and self.on('fork') is not None); self.left -= self.jam
        self.goal = slide, lift; self.heard = t

    def on(self, where):
        return next((x for x, p in self.at.items() if p == where), None)

    def step(self, t, dt, place):
        """place: at whose rails the robot stands, or None."""
        self.place = place
        if t-self.heard <= 1.0:
            go = lambda x, to, v: x+max(-v*dt, min(v*dt, to-x)); s, h = self.goal; out = self.slide > .1
            s = min(s, self.f['jam_out']) if self.jam and 'jam_out' in self.f else s; h = max(h, self.lift) if self.jam and 'jam_down' in self.f and out else h; self.slide, was, self.lift = go(self.slide, s, FORK['slide_mps']), self.lift, go(self.lift, h, FORK['lift_mps'])
            here = place if abs(self.slide-REACH) < .02 else self.k if self.slide < .02 else None; edge = FORK['below']
            if was < edge <= self.lift and here and self.on(here):
                self.at[self.on(here)] = 'fork'
            elif was >= edge > self.lift and (x := self.on('fork')) and here:
                self.at[x] = here
        x = self.on(self.k); self.since = (self.since or t) if x and not place else None
        if x and self.since and 'shove_s' in self.f and t-self.since > self.f['shove_s']:
            self.at[x] = 'floor'

    def fork(self, t):
        x = self.on('fork'); deck = self.on(self.k) is not None; return {'t': t, 'slide': self.slide, 'lift': self.lift, 'load_N': 9.81*self.kg[x] if x else 0.0, 'left': deck, 'right': deck, 'support_stowed': self.slide <= FORK['stowed_m'] and self.lift <= FORK['done_m']}

    def rails(self, p, t):
        x = self.on(p); return {'t': t, 'left': x is not None, 'right': x is not None and x not in self.half}


def aroused(c, bot, t):
    """Made-up failures that begin with an event, because nobody can know its time beforehand: c, the trouble of one robot, gets the ordinary one instead, once. dies_loaded_s: its program dies so long after it has taken a load; drain_handling {W, for_s}: its battery empties faster from the start of its first handling on. t: seconds in the same clock as dies_at_s and from_s."""
    if 'dies_loaded_s' in c and bot.cargo:
        c['dies_at_s'] = t+c.pop('dies_loaded_s')
    if 'drain_handling' in c and bot.m and bot.m.hand:
        z = c.pop('drain_handling'); c['drain'] = {'from_s': t, 'until_s': t+z['for_s'], 'W': z['W']}


# ---------------------------------------------------------------- afterwards

def ledger(ev):
    """(broken rules, figures): every load's way through the log, on its own books. A load is taken only by the owner of its task and only from where it is; set down only by who has it; a task with a load is done only after that, at its own target, with the rails occupied."""
    at, token, task, bad, n = {}, {}, {}, [], {'taken': 0, 'placed': 0, 'handling_failed': 0, 'load_lost': 0, 'load_refused': 0}; out = {}
    for e in ev:
        x, k, t, q = e['event'], e['robot'], e['t'], e.get('task'); T = task.get(q); p = e.get('load')
        if x == 'LOADS':
            at.update(e['at']); token.update(dict.fromkeys(e['at'], 0))
        elif x == 'TASK' and p:
            task[q] = {'load': p, 'to': e['to'], 'owner': None, 'version': 0, 'placed': None, 'open': True}
        elif x == 'OWNER' and T:
            T.update(owner=k or None, version=e['version'])
        elif x == 'HANDLING':
            out[k] = t
        elif x == 'HANDLING FAILED':
            n['handling_failed'] += 1; out.pop(k, None)
        elif x in ('LOADED', 'PLACED'):
            out.pop(k, None); was, to = (e['at'], k) if x == 'LOADED' else (k, e['at'])
            if at.get(p, 0) != was or token.get(p) != e['token'] or to in at.values():
                bad.append(f"{t}: {k} {x.lower()} {p} at {e['at']} with token {e['token']}, the log has it at {at.get(p)} with {token.get(p)}")
            if not T or T['load'] != p or T['open'] and (T['owner'] != k or T['version'] != e['version']):      # a take that was under way when its task was cancelled is allowed
                bad.append(f'{t}: {k} {x.lower()} {p} for {q}, which is not its task')
            if x == 'PLACED' and T and e['at'] != T['to']:
                bad.append(f"{t}: {p} set down at {e['at']}, it belongs to {T['to']}")
            at[p] = to; token[p] = token.get(p, 0)+1; n['taken' if x == 'LOADED' else 'placed'] += 1
            if x == 'PLACED' and T:
                T['placed'] = t
        elif x == 'LOAD LOST':
            at[p] = None; token[p] = token.get(p, 0)+1; n['load_lost'] += 1
        elif x == 'LOAD REFUSED':
            n['load_refused'] += 1
        elif x in ('START', 'GO', 'HOME') and k in out:
            bad.append(f'{t}: {k} {x.lower()} in the middle of a handling')
        elif x == 'DONE' and T:
            if T['placed'] is None or at.get(T['load']) != T['to'] or not e.get('rails'):
                bad.append(f"{t}: {q} counted as done, but {T['load']} is at {at.get(T['load'])}, rails {'occupied' if e.get('rails') else 'not confirmed'}")
            T['open'] = False
        elif x in ('FAILED', 'CANCELLED') and T:
            T['open'] = False
    n['at_end'] = at; return bad, n


def rails_at(place, G):
    """Middle of the rails of a place in the hall: x, y, heading of the robot on its pad."""
    x, y, w = G[place]['work']; w = math.radians(w); return x+REACH*math.cos(w), y+REACH*math.sin(w), w


def judge(run, ev, T, G, loads, lost=()):
    """The scorer: (figures, reasons to fail) from RUN/payload.csv, true poses and touches written by the simulator, and T, true t, x, y, yaw of every robot. loads: from scenario.json; lost: those the scenario expects to be lost."""
    import numpy as np
    if not os.path.exists(run+'/payload.csv'):
        return {'moves': [], 'touches': [], 'number_of_touches': None}, ['the log of the loads is missing']
    pose, touch = {}, []
    for r in csv.DictReader(open(run+'/payload.csv')):
        if r['what'] == 'pose':
            pose.setdefault(r['load'], []).append([float(r[c]) for c in ('t', 'x', 'y', 'z', 'yaw', 'tilt_deg')])
        elif r['what'] == 'touch' and r['load'] not in lost:
            touch.append({'t': float(r['t']), 'load': r['load'], 'with': r['with']})
    pose = {k: np.array(v) for k, v in pose.items()}; why, moves = [], []; wrap = lambda a: (a+math.pi/2) % math.pi-math.pi/2; rest = PAY['deck']['top']+PAY['load']['size'][2]/2      # turned by half a turn it is the same box
    part = lambda q, a, b: q[(q[:, 0] >= a) & (q[:, 0] <= b)]
    a, b = (next((e['t'] for e in ev if e['event'] == x), None) for x in ('READY', 'END')); there = {p for p, v in loads.items() if not v.get('missing')}
    if a is None or b is None or set(pose) != there or any(np.diff(np.r_[a, part(q, a, b)[:, 0], b]).max() > .3 for q in pose.values()):      # what the log does not show cannot be judged
        why.append('the log of the loads is not complete')
    for p, q in pose.items():                                                    # a load that nobody took: still where it was, also after a try to lift it
        if len(q) and not any(e['event'] == 'LOADED' and e['load'] == p for e in ev):
            far, low = float(np.hypot(*(q[-1, 1:3]-q[0, 1:3]))), float(abs(q[-1, 3]-q[0, 3])); moves.append({'t': float(q[-1, 0]), 'what': 'left', 'load': p, 'at': loads[p]['at'], 'moved_m': round(far, 4), 'tilt_deg': round(float(q[-1, 5]), 2), 'low_m': round(low, 4), 'ok': far <= LIMIT['place_m'] and low <= LIMIT['drop_m'] and float(q[-1, 5]) <= LIMIT['tilt_deg']})
    for i, e in enumerate(ev):
        k, p = e['robot'], e.get('load')
        if e['event'] == 'PLACED':
            q = part(pose[p], e['t'], e['t']+LIMIT['hold_s']) if p in pose else np.empty((0, 6)); d = {'t': e['t'], 'what': 'placed', 'load': p, 'at': e['at'], 'ok': False}
            if len(q):
                x, y, w = rails_at(e['at'], G); d.update(error_m=round(float(np.hypot(q[:, 1]-x, q[:, 2]-y).max()), 4), error_deg=round(math.degrees(float(abs(wrap(q[:, 4]-w)).max())), 2), tilt_deg=round(float(q[:, 5].max()), 2), low_m=round(float(rest-q[:, 3].min()), 4))
                d['ok'] = d['error_m'] <= LIMIT['place_m'] and d['error_deg'] <= LIMIT['place_deg'] and d['tilt_deg'] <= LIMIT['tilt_deg'] and abs(d['low_m']) <= LIMIT['drop_m']
            moves.append(d)
        elif e['event'] == 'LOADED' and p not in lost:                           # on the deck, until the next handling of this robot or the end: seen from the robot it must not move
            end = next((o['t'] for o in ev[i+1:] if o['robot'] == k and o['event'] in ('HANDLING', 'FAULT')), ev[-1]['t']); q = part(pose[p], e['t'], end) if p in pose else np.empty((0, 6)); d = {'t': e['t'], 'what': 'carried', 'load': p, 'at': k, 'ok': False}
            if len(q):
                r = T[k]; keep = np.r_[True, np.diff(r[:, 0]) > 0]; r = r[keep]; x, y, w = (np.interp(q[:, 0], r[:, 0], c) for c in (r[:, 1], r[:, 2], np.unwrap(r[:, 3]))); u, v = q[:, 1]-x, q[:, 2]-y; a, b = u*np.cos(w)+v*np.sin(w), v*np.cos(w)-u*np.sin(w)
                d.update(slip_m=round(float(np.hypot(a-a[0], b-b[0]).max()), 4), tilt_deg=round(float(q[:, 5].max()), 2), low_m=round(float(rest-q[:, 3].min()), 4), seconds=round(float(q[-1, 0]-q[0, 0]), 1)); d['ok'] = d['slip_m'] <= LIMIT['slip_m'] and d['tilt_deg'] <= LIMIT['tilt_road_deg'] and d['low_m'] <= LIMIT['drop_m']
            moves.append(d)
        elif e['event'] == 'HANDLING':
            end = next((o['t'] for o in ev[i+1:] if o['robot'] == k and o['event'] in ('LOADED', 'PLACED', 'HANDLING FAILED', 'FAULT')), ev[-1]['t']); q = part(T[k], e['t'], end); far = float(np.hypot(q[:, 1]-q[0, 1], q[:, 2]-q[0, 2]).max()) if len(q) else 9.0; moves.append({'t': e['t'], 'what': 'handling', 'load': p, 'at': e['at'], 'base_m': round(far, 4), 'ok': far <= LIMIT['base_m']})
    words = {'left': 'a load that nobody took is not where it was', 'placed': 'a load was not set down where it belongs', 'carried': 'a load slipped or tilted on the way', 'handling': 'the robot moved while its fork was out'}
    why += [words[w] for w in words if any(m['what'] == w and not m['ok'] for m in moves)]
    if len(touch) > LIMIT['touches']:
        why.append(f"load or fork touched {', '.join(sorted({x['with'] for x in touch})[:4])}")
    for p, where in ledger(ev)[1]['at_end'].items():                             # the books at the end against where the load truly is
        if where not in PLACES or p not in pose:
            continue
        x, y, w = rails_at(where, G); initial = loads.get(p, {}); off = initial.get('off', (0, 0, 0))
        untouched_shift = (initial.get('at') == where and any(off) and
                           not any(e['event'] in ('LOADED', 'PLACED', 'LOAD LOST') and e.get('load') == p for e in ev))
        if untouched_shift:
            # A station in the books is not a promise that its original, deliberately
            # misaligned load has been placed correctly. The declared refusal case must
            # leave that free load exactly where the world builder spawned it, not move
            # it to the nominal centre. Same local-frame transform as make_run.carrier.
            u, v, deg = off
            x, y = x+u*math.cos(w)-v*math.sin(w), y+u*math.sin(w)+v*math.cos(w)
            w += math.radians(deg); q = pose[p]
            d = {'t': float(q[-1, 0]), 'what': 'declared_shift_untouched', 'load': p,
                 'at': where, 'expected_xy': [x, y], 'declared_off': list(off),
                 'error_m': round(float(np.hypot(q[:, 1]-x, q[:, 2]-y).max()), 4),
                 'error_deg': round(math.degrees(float(abs(wrap(q[:, 4]-w)).max())), 2),
                 'tilt_deg': round(float(abs(q[:, 5]).max()), 2),
                 'low_m': round(float(abs(q[:, 3]-rest).max()), 4)}
            # Use the original placement/height/tilt limits for the whole trace;
            # never grant this shifted datum after a load move or a different book station.
            d['ok'] = (float(np.hypot(q[:, 1]-x, q[:, 2]-y).max()) <= LIMIT['place_m'] and
                       math.degrees(float(abs(wrap(q[:, 4]-w)).max())) <= LIMIT['place_deg'] and
                       float(abs(q[:, 5]).max()) <= LIMIT['tilt_deg'] and
                       float(abs(q[:, 3]-rest).max()) <= LIMIT['drop_m'])
            moves.append(d)
            if not d['ok']:
                why.append(f'{p} did not stay at its declared initial shifted pose at {where}')
        elif math.dist(pose[p][-1, 1:3], (x, y)) > LIMIT['place_m']+.05:
            why.append(f'{p} is not at {where}, where the books have it')
    return {'moves': moves, 'touches': touch[:50], 'number_of_touches': len(touch)}, why
