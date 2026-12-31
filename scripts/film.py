#!/usr/bin/env python3
"""Films a live run with one Gazebo camera sensor. Every camera picture is a native render of the running simulation.
film.py RUN_DIR R01,R02,...        live: moves the camera and writes shots.csv (when it showed what) until SIGINT; started by launch.sh --film. plugins/film.cpp records uncut.mp4
film.py --cut RUN_DIR OUT.mp4      short version: long drives sped up, name tags in wide views, and beside the picture what the hub knew at that moment (board.py): robots, tasks, bids
film.py --panel RUN_DIR SECONDS OUT.png    one picture of the panel alone
The camera follows events.jsonl and the robots' own localisation. It never reads the true poses."""
import csv
import functools
import json
import math
import multiprocessing
import os
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

import card
from board import PARTS, WORD, Board
from routes import G, ROOT, gate_at, place

CFG = yaml.safe_load(open(ROOT+'/config/fleet.yaml')); W, H, FPS = 1280, 720, 15; CARD_S = 8
VIEWS = {'bays': ((8.25, 14.0, 7.6), (8.25, 1.6, .3)), 'apron': ((9.4, 15.6, 11.5), (9.4, 4.6, 0)), 'hall': ((20, -14.5, 31), (20, 12.2, 0)), 'GATE-A': ((12.6, 10.6, 6.2), (7.0, 4.6, .2)), 'GATE-B': ((10.0, 10.0, 5.0), (12.0, 6.6, .2)), 'repair': ((18.7, 9.6, 6.4), (18.7, 3.1, .2))}
SPEED = {'follow': 2, 'bays': 1.5, 'apron': 2, 'hall': 4, 'GATE-A': 2, 'GATE-B': 2, 'station': 1.5, 'tow': 2, 'repair': 2, 'tile': 1.5}
FOV = 1.047; ABOVE = np.array([0, -4.2, 7.5]); CLOSE = np.array([0, -3.3, 4.6])      # a robot on its own is followed from above; two coupled ones from nearer


def station_view(goal, other=None):
    """A place behind and beside the robot at its goal from which nothing hides it. With a second pad: both in the picture."""
    import validate as V
    boxes = [b for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')) if b[0] != 'FLOOR']; x, y, a = goal[0], goal[1], math.radians(goal[2]); u, v = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    both = [(x, y)]+([tuple(other[:2])] if other else []); x, y = np.mean(both, axis=0)
    for back in (4.6, 5.4, 3.8) if other else (3.4, 2.6, 4.4, 1.6):
        for z in (2.7, 3.6, 4.8):
            for side in (1.2, -1.2, 0.0, 2.4, -2.4) if other else (1.9, -1.9, 3.0, -3.0):
                e = np.array([x, y])-back*u+side*v; s = np.linspace(0, .93, 40)[:, None]; P = np.concatenate([np.r_[e, z]*(1-s)+np.array([*b, .55])*s for b in both])
                if .4 < e[0] < 39.6 and .4 < e[1] < 27.6 and not any(((V.dist(P[:, 0], P[:, 1], b) < .15) & (P[:, 2] > b[6]-.1) & (P[:, 2] < b[7]+.1)).any() for b in boxes):
                    return tuple(e)+(z,), (x+.5*u[0], y+.5*u[1], .45)
    return (x-3*u[0], y-3*u[1], 6.0), (x, y, .4)


def tile_view(box, robot=None):
    """From straight above, so that no rack hides the broken tile or the robot (x, y) that has just seen it."""
    c = np.array([(box[0]+box[2])/2, (box[1]+box[3])/2]); m, h = (c, 6.5) if robot is None else ((c+robot)/2, 1.25*math.dist(c, robot)+5.5); return (m[0], m[1]-.02, h), (*m, .2)


def whole(f):
    """New complete lines of a file that another program is still writing to. A line that is only half there is left for the next time."""
    while True:
        at = f.tell(); ln = f.readline()
        if not ln.endswith('\n'):
            f.seek(at); return
        yield ln


def live(run, names):
    import rclpy
    from gazebo_msgs.srv import SetEntityState
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO); stop = []; signal.signal(signal.SIGINT, lambda *_: stop.append(1)); n = rclpy.create_node('film'); cli = n.create_client(SetEntityState, '/lab/set_entity_state')
    eyes = functools.lru_cache(None)(lambda s, s2=None: station_view(G[s]['work'], s2 and G[s2]['work'])); ev, where = [], {}; log = None; pose = None; shot, since, shown, t = ('bays', '', ''), 0.0, set(), 0.0
    out = open(run+'/shots.csv', 'w', buffering=1); out.write('t,shot,robot,task\n')

    def pick(t):
        """(view, robot, task) for this moment, most important first."""
        ready = next((e['t'] for e in ev if e['event'] == 'READY'), None); job, there, wait = {}, {}, {}
        for e in ev:
            k = e['robot']
            if e['event'] == 'START' and e['station'] in G:
                job[k] = e['task'], e['station']
            elif e['event'] in ('HOME', 'FAULT', 'DISABLED'):
                job.pop(k, None)
            elif e['event'] == 'ARRIVED':
                there[k, e['task']] = e['t']
            elif e['event'] == 'WAIT' and str(e['needs']).startswith('GATE') and not e['at'].startswith('CHG'):
                wait[k] = [e['needs'], None]
            elif e['event'] == 'GO' and k in wait:
                wait[k][1] = e['t']
        last = lambda *w: next((e for e in reversed(ev) if e['event'] in w), None); fault, charge, start = last('FAULT'), last('CHARGE', 'CHARGED'), last('START')
        if ready is None or t < ready+5 or last('END'):
            return 'bays', '', ''
        if any(e['event'] == 'FAULT' and 'action' in e for e in ev):                                         # the whole fleet has stopped
            return 'hall', '', 'stop'
        if fault and fault['robot'] in where and t < fault['t']+8:
            return 'follow', fault['robot'], 'fault'
        down, front, dropped, back = last('DISABLED'), last('IN FRONT'), last('DROPPED', 'TOW BROKE'), last('HOME', 'ABANDONED', 'FAULT'); fetch = next((e for e in reversed(ev) if e['event'] == 'START' and e['kind'] == 'recovery'), None)
        if down and down['robot'] in where and t < down['t']+9:                                              # out of order: it stands there, warns the others and asks for help
            return 'follow', down['robot'], 'down'
        if fetch and not (dropped and dropped['t'] > fetch['t']) and down and fetch['t'] > down['t']:          # the tower comes, couples, tows
            if front and front['t'] > fetch['t'] or math.dist(where[fetch['robot']][:2], where[down['robot']][:2]) < 6.5:
                return ('repair', fetch['robot'], 'tow') if math.dist(where[down['robot']][:2], (18.7, 3.3)) < 2.6 else ('tow', fetch['robot'], down['robot'])
        if dropped and dropped['event'] == 'DROPPED' and down and not any(e['event'] == 'HEALTHY' and e['t'] > dropped['t'] and t > e['t']+4 for e in ev) and (t < dropped['t']+12 or any(e['event'] in ('CHECK', 'HEALTHY') and e['t'] > dropped['t'] for e in ev)):
            return 'repair', dropped['other'], 'repair'
        low, joint, tile = last('LOW'), last('JOINT WORK'), next((e for e in reversed(ev) if e['event'] == 'HAZARD' and e['kind'] == 'broken tile'), None)
        if tile and t < tile['t']+(14 if tile['state'] == 'active' else 7):                                                                         # somebody has seen a broken tile, or it was repaired
            return 'tile', tile['robot'], tile['id']
        if low and low['robot'] in job and t < low['t']+12:                                                  # a robot hands its work over
            return 'station', low['robot'], low['task']
        load = last(*LOADS)
        if load and load['robot'] in where and t < load['t']+7:                                              # a battery fault shows, or is over
            return 'follow' if load['robot'] in job or load['event'] in ('SHELTER', 'LEAVES SHELTER', 'BLOCKED') else 'bays', load['robot'], 'load'
        if joint and joint['robot'] in job and t < joint['t']+joint['seconds']+2:                            # two robots work together
            return 'station', joint['robot'], joint['task']
        near = [(there.get((k, q), 1e9), ('station', k, q) != shot, k, q) for k, (q, s) in job.items() if ('station', k, q) not in shown and k in where and math.dist(where[k][:2], G[s]['work'][:2]) < 2.2 and t < there.get((k, q), 1e9)+3.5]
        if near:
            return 'station', *min(near)[2:]
        if charge and t < charge['t']+5:
            return 'bays', charge['robot'], 'charge'
        if len(job) == 1 and len(names) < 3:                                                                                  # a robot on its own is followed
            return 'follow', *next((k, q) for k, (q, _) in job.items())
        if start and t < start['t']+5:
            return 'apron', '', ''
        gate = next(((g, k) for k, (g, go) in wait.items() if go is None or t < go+5), None)
        return (*gate, '') if gate else ('hall' if job else 'bays', '', '')
    centre, wall, hidden, seen = None, time.monotonic(), 0, None
    while not stop:
        rclpy.spin_once(n, timeout_sec=.01); time.sleep(.02)
        if log is None:
            if not os.path.exists(run+'/events.jsonl') or not os.path.exists(run+'/belief.csv'):
                continue
            log, pos = open(run+'/events.jsonl'), open(run+'/belief.csv')
        ev += [json.loads(ln) for ln in whole(log)]
        for r in (ln.split(',') for ln in whole(pos)):                                           # where the robots think they are
            if r[0] != 't' and len(r) > 4:
                t = float(r[0]); where[r[1]] = float(r[2]), float(r[3])
        want = pick(t)
        if want != shot and t-since > 3.5:
            if shot[0] == 'station' and any(e['event'] == 'ARRIVED' and e['robot'] == shot[1] and e['task'] == shot[2] for e in ev):
                shown.add(shot)
            shot, since = want, t; out.write(f'{t:.3f},{",".join(shot)}\n')
        for e in ev[hidden:]:                                                                                # a repaired tile disappears from the picture
            if e['event'] == 'HAZARD' and e['kind'] == 'broken tile' and e['state'] == 'cleared' and cli.service_is_ready():
                r = SetEntityState.Request(); r.state.name = e['id']; r.state.pose.position.z = -1.0; r.state.pose.orientation.w = 1.0; cli.call_async(r)
        hidden = len(ev)
        if shot[0] in ('follow', 'tow') and shot[1] in where:                                                # glides after the robot; its position estimate comes ten times a second
            goal_xy, now = np.array(where[shot[1]][:2]), time.monotonic(); centre = goal_xy if centre is None or np.hypot(*(goal_xy-centre)) > 4 else centre+(goal_xy-centre)*(1-math.exp(-(now-wall)/.6)); wall = now
            at = (*centre, .4); eye = tuple(np.array(at)+(CLOSE if shot[0] == 'tow' or shot[2] == 'down' else ABOVE))
        elif shot[0] == 'tile':
            seen = seen if seen and seen[0] == (shot, since) else ((shot, since), where.get(shot[1])); eye, at = tile_view(next(e['box'] for e in ev if e['event'] == 'HAZARD' and e['id'] == shot[2]), seen[1]); centre, wall = None, time.monotonic()      # where the robot was when the picture began
        else:
            mine = shot[0] == 'station' and next(e['station'] for e in ev if e['event'] == 'START' and e['task'] == shot[2] and e['robot'] == shot[1]); job = shot[2].split('+')[0]
            mate = next((e['station'] for e in reversed(ev) if mine and '+H' in shot[2]+(e.get('task') or '') and e['event'] == 'START' and e['task'].split('+')[0] == job and e['station'] != mine), None)      # a joint job: the other pad belongs in the picture
            eye, at = eyes(mine, mate) if mine else VIEWS['apron' if shot[0] in ('follow', 'tow') else shot[0]]; centre, wall = None, time.monotonic()
        if (eye, at) != pose and cli.service_is_ready():
            pose = (eye, at); r = SetEntityState.Request(); r.state.name = 'observer'; p, q = r.state.pose.position, r.state.pose.orientation; p.x, p.y, p.z = map(float, eye); dx, dy, dz = (at[i]-eye[i] for i in range(3))
            yaw, pitch = math.atan2(dy, dx), -math.atan2(dz, math.hypot(dx, dy)); cp, sp, cy, sy = math.cos(pitch/2), math.sin(pitch/2), math.cos(yaw/2), math.sin(yaw/2); q.w, q.x, q.y, q.z = cp*cy, -sp*sy, sp*cy, cp*sy; cli.call_async(r)
    os._exit(0)


# ---------------------------------------------------------------- the panel beside the picture

BACK, INK, SOFT, LINE = (25, 25, 25), (239, 239, 239), (156, 156, 156), (58, 58, 58); HUE = [tuple(int(h[i:i+2], 16) for i in (0, 2, 4)) for h in ('338ced', 'e76624', '00a888', 'd28e05', 'e24d8b', '0aac23')]      # one fixed colour per part of the cost
LOADS = {'EXTRA LOAD': lambda who, e: f"{who} draws {e['extra_W']} W more than it should (injected fault). From now on its forecasts include that", 'NO READING': lambda who, e: f"{who} gets no battery readings (injected fault). It assumes {e['extra_W']} W more and does not go on with its task",
         'LOAD GONE': lambda who, e: f"{who}: the extra load is gone, measured {'in its bay' if e['measured'] == 'standing' else 'while driving'}. It can bid again", 'READING BACK': lambda who, e: f'{who} reads its battery again', 'NEEDS CHECK': lambda who, e: f"{who}: {e['held_W']} W extra only while driving. Standing still cannot clear that",
         'SHORT': lambda who, e: f"{who} would come home with {e['home_pct']:.0f} %, the reserve is 20 %. It looks for a place off the lanes", 'SHELTER': lambda who, e: f"{who} turns off to {e['place']}: "+('the charger there (simulated)' if e['place'] == 'REPAIR' else 'it waits off the lanes, nobody is blocked'),
         'LEAVES SHELTER': lambda who, e: f"{who} drives on home, {e['pct']:.0f} % in its battery", 'BLOCKED': lambda who, e: f"{who}: no open road home because of {', '.join(e['by']) or 'closed roads'}"+('. It waits, the road may open again' if e['code'] == 'closed' else '')}
STATE = {'IDLE': 'free', 'BIDDING': 'bidding', 'RESERVED': 'reserved', 'BUSY': 'busy', 'RETURNING': 'going home', 'CHARGING': 'recharging', 'OFFERED': 'offers help', 'DISABLED': 'CANNOT DRIVE', 'TOWING': 'towing', 'TOWED': 'is towed', 'REPAIR': 'in repair', 'CHECK': 'health check', 'FAULT': 'FAULT'}


@functools.lru_cache(None)
def font(size, bold=False):
    from PIL import ImageFont
    return ImageFont.truetype(f"/usr/share/fonts/truetype/dejavu/DejaVuSans{'-Bold' if bold else ''}.ttf", size)


def fit(d, text, f, width):
    """Shorten a text to a width."""
    while d.textlength(text, font=f) > width:
        text = text[:-2].rstrip()+'…'
    return text


def chip(d, x, y, k, w=52, h=26):
    c = CFG['robots'][k]['colour']; d.rounded_rectangle((x, y, x+w, y+h), 6, fill=tuple(c)); d.text((x+w/2, y+h/2), k, font=font(17, True), fill=(20, 20, 20) if sum(c) > 420 else (255, 255, 255), anchor='mm')


def panel(b, top):
    """The hub's view as a 1920x1080 picture; the camera picture goes into its upper left corner. b: Board.at(..). top: longest bar in cost points, the same for the whole film."""
    from PIL import Image, ImageDraw
    im = Image.new('RGB', (1920, 1080), BACK); d = ImageDraw.Draw(im); x0, x1 = W+24, 1920-24; d.text((x0, 16), 'Fleet hub', font=font(28, True), fill=INK); d.text((x1, 22), f"{b['clock_s']:.0f} s simulated", font=font(20), fill=SOFT, anchor='ra')
    y = 64; d.text((x0, y), 'Robots', font=font(20, True), fill=INK); d.text((x1, y+3), 'battery (simulated)', font=font(16), fill=SOFT, anchor='ra'); y += 32
    for k, r in b['robots'].items():
        chip(d, x0, y+4, k); d.text((x0+64, y+7), r['controller'], font=font(17), fill=SOFT); word = STATE[r['state']]+(f" {'with' if r['state'] == 'BUSY' else 'for'} {r['task']}" if r['task'] and r['state'] in ('RESERVED', 'BUSY') and '-' not in r['task'] else ''); word = 'waits, '+word if r['waits'] and r['state'] != 'FAULT' else word; word = r['load']+', '+word if r['load'] else word; word = 'off the lanes, '+r['refuge'] if r['refuge'] and r['state'] == 'RETURNING' else word; bold = r['state'] == 'FAULT' or bool(r['load'])
        d.text((x0+190, y+6), fit(d, word, font(18, bold), 240), font=font(18, bold), fill=INK if r['state'] != 'IDLE' or bold else SOFT); bx = x1-150; d.rounded_rectangle((bx, y+10, bx+96, y+24), 4, fill=LINE); w = 96*r['pct']/100
        if w >= 3:
            d.rounded_rectangle((bx, y+10, bx+w, y+24), 4, fill=(200, 200, 200))
        d.line((bx+96*.2, y+7, bx+96*.2, y+27), fill=INK, width=2); d.text((x1, y+6), f"{r['pct']:.0f}%", font=font(17), fill=INK, anchor='ra'); y += 35
    d.text((x1, y+2), '+W = extra load (injected fault, simulated)     mark = 20 % reserve', font=font(14), fill=SOFT, anchor='ra'); y += 20; d.line((x0, y+6, x1, y+6), fill=LINE); y += 18; d.text((x0, y), 'Tasks', font=font(20, True), fill=INK); d.text((x1, y+3), 'work at stations is a simulated pause', font=font(16), fill=SOFT, anchor='ra'); y += 32
    rows = b['tasks']; done = [q for q in rows if q['state'] in ('DONE', 'FAILED', 'CANCELLED')]; hide = {q['id'] for q in done[:max(0, len(rows)-13)]}; f = font(17)
    if hide:
        d.text((x0, y), f'{len(hide)} earlier tasks settled', font=f, fill=SOFT); y += 26
    for q in rows:
        if q['id'] in hide:
            continue
        over = q['state'] in ('DONE', 'FAILED', 'CANCELLED', 'PLANNED'); ink = SOFT if over else INK; d.text((x0, y), q['id'], font=font(17, True), fill=ink); d.text((x0+56, y), q['station'], font=f, fill=ink); d.text((x0+166, y), q['kind'], font=f, fill=SOFT); word = WORD[q['state']]
        word += f" ({q['robot']})" if q['robot'] and q['state'] != 'CANCELLED' else ''; d.text((x1, y), word, font=font(17, not over), fill=ink, anchor='ra'); y += 26
    kp = b['kpi']; y = 976; d.line((x0, y-10, x1, y-10), fill=LINE); cell = (x1-x0)/5
    for i, (name, v) in enumerate((('done', kp['done']), ('waiting', kp['waiting']), ('handed over', kp['handovers']), ('helpers', kp['helpers']), ('repaired', kp['repaired']))):
        d.text((x0+i*cell, y), str(v), font=font(34, True), fill=INK); d.text((x0+i*cell, y+46), name, font=font(16), fill=SOFT)
    d.line((0, H, W, H), fill=LINE); d.line((W, 0, W, 1080), fill=LINE); a = b['auction']; y = H+14
    if not a:
        d.text((24, y), 'No auction yet', font=font(24, True), fill=INK); return im
    head = f"Auction {a['id']}: {a['task']}, {a['kind']} at {a['station']}" if a['type'] == 'normal' else f"{card.KIND[a['type']].capitalize()} {a['id']}: {a['task']}"; w = a['winner']
    says = f"{w} ({b['robots'][w]['controller']}) wins: {a['rule']}" if w else 'nobody can take it now, it waits' if a['nobody'] else 'bids are coming in'
    if w and d.textlength(head, font=font(24, True))+d.textlength(says, font=font(21, True)) > W-90:
        says = f"{w} wins: {a['rule']}"
    d.text((24, y), head, font=font(24, True), fill=INK); d.text((W-24, y+4), says, font=font(21, bool(w)), fill=INK, anchor='ra'); y += 40; x = 24
    for (_, name), c in zip(PARTS, HUE):                                                                      # legend
        d.rounded_rectangle((x, y+4, x+14, y+18), 3, fill=c); d.text((x+20, y), name, font=font(16), fill=SOFT); x += 20+d.textlength(name, font=font(16))+22
    d.text((W-24, y), 'cost points     way', font=font(16), fill=SOFT, anchor='ra'); y += 30; row = min(32, (1080-y-8)/max(1, len(b['robots']))); left, wide = 190, W-190-250
    for k in b['robots']:
        chip(d, 24, y+1, k, 46, 24); d.text((78, y+3), b['robots'][k]['controller'], font=font(16), fill=SOFT); q = a['bids'].get(k)
        if q:
            x = left
            for (p, _), c in zip(PARTS, HUE):
                n = q['parts'][p]/top*wide
                if n >= 3:
                    d.rectangle((x, y+4, x+n-2, y+22), fill=c)                                                # 2 px of background between the parts
                x += n
            best = k == w; note = 'wins' if best else a['out'].get(k, '').replace('cannot leave its bay now, ', 'blocked by ').replace(' is in the way', ''); d.text((x+10, y+2), fit(d, note, font(17, best), W-110-60-x), font=font(17, best), fill=INK if best else SOFT); d.text((W-110, y+2), f"{q['total']:.2f}", font=font(18, best), fill=INK, anchor='ra'); d.text((W-24, y+2), f"{q['distance_m']:.0f} m", font=font(18, best and a['policy'] == 'nearest'), fill=INK if best else SOFT, anchor='ra')
        elif k == a['by']:
            d.text((left, y+2), 'asks the others', font=font(17, True), fill=INK)
        elif k in a['passes']:
            d.text((left, y+2), fit(d, 'no bid: '+a['passes'][k], font(17), wide), font=font(17), fill=SOFT)
        y += row
    return im


def draw(now):
    """One panel as PNG, drawn by a worker process."""
    import cv2
    return cv2.imencode('.png', np.asarray(panel(SHOW['board'].at(now), SHOW['top']))[:, :, ::-1])[1]


SHOW = {}


def cut(run, dst):
    """Pick source frames at each view's speed, add one line of text and the panel, encode at 30 frames per second."""
    import cv2
    from PIL import Image, ImageDraw
    B = Board(run); ev = B.ev; law = B.law; S = [(0, 'bays', '', '')]+[(float(s['t']), s['shot'], s['robot'], s['task']) for s in csv.DictReader(open(run+'/shots.csv'))]; t = np.loadtxt(run+'/frames.csv', skiprows=1); ready = next(e['t'] for e in ev if e['event'] == 'READY'); names = sorted(law); top = max([e['total'] for e in ev if e['event'] == 'BID']+[1])
    P = {}
    for r in csv.DictReader(open(run+'/belief.csv')):
        P.setdefault(r['robot'], []).append((float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
    P = {k: np.array(v) for k, v in P.items()}; pos = lambda k, now: np.array([np.interp(now, P[k][:, 0], P[k][:, c]) for c in (1, 2)]); turn = {k: np.unwrap(b[:, 3]) for k, b in P.items()}
    moves = lambda k, now: np.hypot(*(pos(k, now+.5)-pos(k, now-.5))) > .05 or abs(np.diff(np.interp((now-.5, now+.5), P[k][:, 0], turn[k]))[0]) > .1          # turning on the spot is moving too
    slow = [(e['t']-3, e['t']+6) for e in ev if e['event'] == 'FAULT' and 'action' in e]+[(e['t'], e['t']+3) for e in ev if e['event'] in ('ANNOUNCE', 'FAULT')]                            # auctions are shown at normal speed
    speed = lambda i: min([SPEED[view[i][0]]]+[1 for a, b in slow if a <= t[i] <= b])

    def text(i):
        (s, k, q), now = view[i], t[i]; of = lambda *w: [e for e in ev if e['event'] in w and e['robot'] == k and e['t'] <= now]; who = f'{k} ({law[k]})' if k in law else ''
        halt = next((e for e in ev if e['event'] == 'FAULT' and 'action' in e and e['t'] <= now), None)
        if halt:
            return f"{halt['robot']} ({law[halt['robot']]}) {halt['cause'].split(' (')[0]}: the whole fleet has stopped"
        if q == 'fault':
            return f"{who} is out of service: {of('FAULT')[-1]['cause']}" if of('FAULT') else f'{who} is in trouble'
        if q == 'down':
            return f"{who} cannot drive any more ({of('DISABLED')[-1]['cause']}). It warns the others and asks them for help" if of('DISABLED') else f'{who} is in trouble'
        if s == 'tile':
            z = [e for e in ev if e['event'] == 'HAZARD' and e['id'] == q and e['t'] <= now]; return f'{q} is repaired: the lane is open again for everybody' if z and z[-1]['state'] == 'cleared' else f"{who} sees a broken tile on {z[-1]['place']} (simulated sensor), warns all others" if z else f'{who} comes near a broken tile'
        if q == 'tow' or s == 'tow':
            z = [e['event'] for e in of('IN FRONT', 'COUPLED', 'DROPPED', 'TOW BROKE')]; v = next(e['robot'] for e in reversed(ev) if e['event'] == 'DISABLED' and e['t'] <= now); return f'{who} comes to fetch {v}' if not z else f'{who} stands in front of {v}, the drawbar closes' if z[-1] == 'IN FRONT' else f'{who} tows {v} to the repair bay, at most 0.2 m/s' if z[-1] == 'COUPLED' else f'{who} has let go of {v}' if z[-1] == 'DROPPED' else f'{who}: the drawbar opened, both stop'
        if q == 'repair':
            z = of('REPAIR', 'CHECK', 'HEALTHY', 'CHECK FAILED'); return f'{who} stands in the repair bay: simulated repair, it only waits' if not z or z[-1]['event'] == 'REPAIR' else f"{who} drives {z[-1]['what'].split()[1]} m by itself: health check" if z[-1]['event'] == 'CHECK' else f"{who} is healthy again ({z[-1]['off_path_m']*100:.1f} cm off its path) and back in service" if z[-1]['event'] == 'HEALTHY' else f'{who} failed its health check'
        if q == 'load':
            e = of(*LOADS)[-1:]; return LOADS[e[0]['event']](who, e[0]) if e else f'{who}: battery fault'
        if q == 'charge':
            return f"{who} recharges at {of('CHARGE', 'CHARGED')[-1]['bay']} (simulated battery)" if of('CHARGE', 'CHARGED') and of('CHARGE', 'CHARGED')[-1]['event'] == 'CHARGE' else f"{who} is full again (simulated battery){', but its extra load is still on' if of('EXTRA LOAD', 'LOAD GONE') and of('EXTRA LOAD', 'LOAD GONE')[-1]['event'] == 'EXTRA LOAD' else ' and can bid'}"
        if s == 'station':
            low, over, both = [e for e in of('LOW') if e['task'] == q], [e for e in of('RELEASED') if e['task'] == q], [e for e in ev if e['event'] == 'JOINT WORK' and e['t'] <= now and ((e['robot'], e['task']) == (k, q) or (e['helper'], e['task']) == (k, q.split('+')[0]))]
            if over:
                return f"{who} has handed the last {over[-1]['left_s']:.0f} s of {q} to {over[-1]['to']} and drives to its charger"
            if low:
                return f'{who}: its battery forecast no longer reaches home above 20 %, it asks the others to take over {q}'
            if both and now < both[-1]['t']+both[-1]['seconds']:
                return f"{who} and {both[-1]['helper'] if both[-1]['robot'] == k else both[-1]['robot']} work on {both[-1]['task']} together, {both[-1]['seconds']:.0f} s (simulated)"
            a = [e for e in of('ARRIVED', 'SERVED', 'SKIPPED') if e['task'] == q]; st = next(e['station'] for e in ev if e['event'] == 'START' and e['task'] == q and e['robot'] == k); kind = next((e['kind'] for e in ev if e['event'] == 'TASK' and e['task'] == q), 'helps').replace('_', ' ')
            return f'{who} arriving at {st} for {q}' if not a else f"{who} at {st}: {kind}, simulated {a[-1]['service_s']:.0f} s pause" if a[-1]['event'] == 'ARRIVED' and a[-1]['service_s'] else f'{who} is at its place at {st} and waits for its partner' if a[-1]['event'] == 'ARRIVED' and '+H' in q and not both else f'{who} is done with the joint work and drives home' if '+H' in q and both else f'{who} is done with {q} and drives home' if a[-1]['event'] == 'SERVED' else f'{who}: {q} was cancelled on the way, no work here'
        if s == 'follow':
            served = [e for e in of('SERVED', 'SKIPPED') if e['task'] == q]; st = next(e['station'] for e in ev if e['event'] == 'START' and e['task'] == q and e['robot'] == k); return f"{who} {'drives home' if served else f'on its way to {st}'}, now at {place(*pos(k, now))}"
        if s.startswith('GATE'):
            w = of('WAIT', 'GO'); return f"{who} waits for {w[-1]['needs']}, reserved for {w[-1]['held_by']}" if w and w[-1]['event'] == 'WAIT' else f'{who}: {s} is free, drives on after {w[-1]["waited_s"]:.0f} s'
        n = sum(bool(moves(j, now)) for j in names); b = board(half(now))['kpi']
        if s == 'bays' and not n:
            return f'{len(names)} robots in their own bays'+(', all tasks settled' if any(e['event'] == 'END' or e['event'] == 'DONE' for e in ev if e['t'] <= now) and not b['waiting']+b['under way'] else '')
        return f"{n} robot{'s' if n != 1 else ''} moving at once, {b['waiting']} task{'s' if b['waiting'] != 1 else ''} waiting"

    board = functools.lru_cache(64)(lambda now: B.at(now)); half = lambda now: math.ceil(now*2)/2                 # the panel changes twice per simulated second, like the hub's own log

    @functools.lru_cache(8)
    def side(now):
        return cv2.imdecode(panels[now], 1)

    @functools.lru_cache(None)
    def banner(line, clock):
        im = Image.new('RGBA', (W, 54), (18, 22, 28, 205)); d = ImageDraw.Draw(im); w = d.textlength(clock, font=font(18)); d.text((22, 11), fit(d, line, font(24, True), W-70-w), font=font(24, True), fill=(255, 255, 255)); d.text((W-22-w, 17), clock, font=font(18), fill=(200, 210, 220)); return np.asarray(im)

    @functools.lru_cache(None)
    def tag(k):
        name = f'{k} {law[k]}' if k in law else 'broken tile (simulated)'; w = int(ImageDraw.Draw(Image.new('RGB', (1, 1))).textlength(name, font=font(16, True)))+12; im = Image.new('RGBA', (w, 22)); d = ImageDraw.Draw(im); c = CFG['robots'][k]['colour'] if k in law else (150, 25, 25); d.rounded_rectangle((0, 0, w-1, 21), 5, fill=(*c, 235)); d.text((6, 1), name, font=font(16, True), fill=(20, 20, 20) if sum(c) > 420 else (255, 255, 255)); return np.asarray(im)

    def paste(f, im, x, y):
        """Blend a small picture with transparency into the BGR frame."""
        x, y = int(x), int(y); a, b, c, e = max(0, y), min(H, y+im.shape[0]), max(0, x), min(W, x+im.shape[1])
        if a < b and c < e:
            p = im[a-y:b-y, c-x:e-x].astype(np.uint16); m = p[:, :, 3:]; f[a:b, c:e] = (f[a:b, c:e]*(255-m)+p[:, :, 2::-1]*m)//255

    def tags(f, i):
        """Names beside the robots in the wide views, from each robot's own position estimate."""
        s, who, q = view[i]; box = next((e['box'] for e in ev if e['event'] == 'HAZARD' and e['id'] == q), None) if s == 'tile' else None
        eye, at = map(np.array, VIEWS[s] if not box else tile_view(box, pos(who, next(z[0] for z in reversed(S) if z[1:] == view[i] and z[0] <= t[i]+1)) if who in P else None)); d = (at-eye)/np.linalg.norm(at-eye); left = np.cross((0, 0, 1), d); left /= np.linalg.norm(left); up = np.cross(d, left); px = W/2/math.tan(FOV/2)
        for k in [*P]+['tile']*bool(box and who):                                                            # over its cover once it is repaired, nothing is written
            v = (np.r_[pos(k, t[i]), 1.15] if k in P else np.array([(box[0]+box[2])/2, box[1]-.55, 0]))-eye; im = tag(k); paste(f, im, W/2-px*(v@left)/(v@d)-im.shape[1]/2, H/2-px*(v@up)/(v@d)-26)
    v = cv2.VideoCapture(run+'/uncut.mp4'); view = [S[i-1][1:] for i in np.searchsorted([s[0] for s in S], t, 'right')]; before, jump = None, []
    for _ in t:                                                                                              # a camera jump shows a few frames late: find the frame where the picture really changes
        ok, raw = v.read()
        if not ok:
            break
        g = cv2.resize(raw, (160, 90)).astype(np.int16); jump.append(0 if before is None else abs(g-before).mean()); before = g
    del view[len(jump):]
    for i in [i for i in range(1, len(view)) if view[i] != view[i-1]]:
        j = i+int(np.argmax(jump[i:i+20])); view[i:j] = [view[i-1]]*(j-i)
    keep, now = [], t[0]
    while now <= t[len(view)-1]:
        i = int(np.searchsorted(t, now)); keep.append(i); now += speed(i)/30
    words = {i: text(i) for i in sorted(set(keep))}                                                          # all captions first: a mistake in one shows at once, not in the middle of the film
    if dst is None:
        print(*dict.fromkeys(f'{view[i][0]:8} {w}' for i, w in words.items()), sep='\n'); return
    R = card.Run(run); stops, seen = {}, set()                                                               # the picture stands still for a decision card: every auction between robots, the first awarded one of the hub, and the first time nobody can take a task
    for a in sorted(R.auctions().values(), key=lambda a: a['t']):
        what = a['type'] if a['type'] != 'normal' else 'awarded' if a['award'] else 'nobody '+a['ask']['task'] if a['nobody'] else None
        k = a['award'] and a['award']['robot']; what = 'back '+k if k and any(e['robot'] == k and e['event'] in ('LOAD GONE', 'READING BACK') and e['t'] < a['t'] for e in ev) and 'back '+k not in seen else what      # the first job after a battery fault
        if what and (a['type'] != 'normal' or what not in seen) and a['end'] < t[-1]-1 and not (a['nobody'] and a['type'] != 'normal' and what+' nobody' in seen):
            seen |= {what} | ({what+' nobody'} if a['nobody'] else set()); stops.setdefault(int(np.searchsorted(t[keep], a['t']-.5)), []).append(a)      # before panel and caption know the result
    SHOW.update(board=B, top=top*1.02); times = sorted({half(t[i]) for i in keep})
    with multiprocessing.Pool(4) as pool:
        panels = dict(zip(times, pool.imap(draw, times, chunksize=4)))
    v = cv2.VideoCapture(run+'/uncut.mp4'); ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', '1920x1080', '-r', '30', '-i', '-', '-c:v', 'h264_nvenc', '-preset', 'p5', '-cq', '23', '-b:v', '0', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', dst], stdin=subprocess.PIPE); n, frame = -1, None
    for at, i in enumerate(keep):
        for a in stops.get(at, []):
            still = np.asarray(card.card(R, a))[:, :, ::-1].tobytes(); [ff.stdin.write(still) for _ in range(30*CARD_S)]
        if i != n:
            while n < i:
                ok, raw = v.read(); n += 1
            f = raw.copy(); s = speed(i)
            if view[i][0] in ('hall', 'apron', 'bays', 'tile'):
                tags(f, i)
            paste(f, banner(words[i], f'shown {s:g}x' if s != 1 else ''), 0, H-54); full = side(half(t[i])).copy(); full[:H, :W] = f; frame = full.tobytes()
        ff.stdin.write(frame)
    ff.stdin.close(); print(f'{len(keep)/30+CARD_S*sum(map(len, stops.values())):.0f} s film with {sum(map(len, stops.values()))} decision cards from {t[-1]-t[0]:.0f} s of recording, ffmpeg exit {ff.wait()}')


if __name__ == '__main__':
    if sys.argv[1] == '--panel':
        B = Board(sys.argv[2]); t0 = next(e['t'] for e in B.ev if e['event'] == 'READY'); panel(B.at(t0+float(sys.argv[3])), 1.02*max(e['total'] for e in B.ev if e['event'] == 'BID')).save(sys.argv[4])
    else:
        cut(sys.argv[2], None if sys.argv[1] == '--captions' else sys.argv[3]) if sys.argv[1] in ('--cut', '--captions') else live(sys.argv[1], sys.argv[2].split(','))
