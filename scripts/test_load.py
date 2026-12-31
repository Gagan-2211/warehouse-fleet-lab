#!/usr/bin/env python3
"""Extra battery load: passing, lasting, coming back, only while driving, no readings, noisy readings. The real estimator (load.py) and the real robot class (market.Agent) in its bay, without a simulator. usage: test_load.py"""
import random

from load import C, Load, injected
from market import B, LOAD, Agent, Mission
from routes import route

DT, IDLE = .1, 40.0; FAR = 'STO-E2W'; far = route('CHG-01', FAR); out = []


def trip(load, fault, until, seen_standing=True, drive=60.0, start=0.0, noise=None):
    """Feeds a load: drives, stands 8 s at a station (if asked), drives home, then stands in the bay. The robot docks at `drive` seconds. Yields the time after every step."""
    n = round((until-start)/DT)
    for i in range(n):
        t = start+(i+1)*DT; moving = t <= drive and not (seen_standing and 25 < t <= 33); extra, meter = injected(fault, t, moving); model = 80.0 if moving else IDLE
        load.read(model+extra+(noise() if noise else 0) if meter else None, model, moving, DT); yield round(t, 1)


def bay(load, pct=80.0):
    """The real robot class in its bay with this load: its answer to a request for the longest trip."""
    a = Agent('R01', pct, lambda m: None, lambda *x: None, lambda: None); a.load = load; return a.judge({'kind': 'task', 'task': 'T01', 'station': FAR, 'service_s': 9.0})


fit = lambda load: not isinstance(bay(load), tuple); assert fit(Load()), 'the reference trip has to be possible without a fault'

# 1. A passing drain, over between 20 s before and 20 s after the robot docks, seen at the station or never seen while standing: a full robot has to be ready for the longest trip again soon after
worst = {}
for W in (60, 92, 160, 260):
    for seen in (True, False):
        for d in [x/2 for x in range(-40, 41)]:
            x = Load(); end = 60+d; ready = None
            for t in trip(x, {'drain': {'from_s': 20 if seen else 34, 'until_s': end, 'W': W}}, max(end, 60)+130, seen):
                if t > max(end, 60) and round(t*10) % 10 == 0 and fit(x):
                    ready = t-max(end, 60); break
            worst.setdefault((W, seen), []).append((ready if ready is not None else 999, d))
slow = {k: max(v) for k, v in worst.items()}; never = {k: [d for r, d in v if r == 999] for k, v in worst.items()}
assert all(r <= 60 for (W, seen), (r, d) in slow.items() if seen), slow
out.append(f"passing drain of 60 to 260 W, over 20 s before to 20 s after docking: full robot ready for the longest trip again after at most {max(r for (W, s), (r, d) in slow.items() if s):.0f} s if it has stood still with it once; "
           + 'never seen while standing: '+', '.join(f"{W} W after at most {max([r for r, d in worst[W, False] if r != 999] or [0]):.0f} s"+(f" but held when it ended {min(never[W, False]):+.1f} to {max(never[W, False]):+.1f} s around docking" if never[W, False] else '') for W in (60, 92, 160, 260)))

# ... that narrow window cannot be told from a dragging brake, so it is treated as one. What ends it: any trip that is possible even with the held load, because driving without it clears it
from sim import STATIONS
can = {}
for W in (60, 92, 160, 260):
    x = Load(); x.drove = float(W); a = Agent('R01', 80.0, lambda m: None, lambda *q: None, lambda: None); a.load = x; can[W] = sum(not isinstance(a.judge({'kind': 'task', 'task': 'T01', 'station': n, 'service_s': 9.0}), tuple) for n in STATIONS)
assert can[60] >= can[92] >= can[160] >= can[260] and can[92] > 0, can
out.append(f'load held as "only while driving": a robot at 80 % can still take a job at '+', '.join(f'{n} of {len(STATIONS)} stations with {W} W' for W, n in can.items())+'; with none left it waits for a check, and says so')

# 2. A lasting drain is still there after ten minutes in the bay, and the robot still counts it
x = Load(); [None for _ in trip(x, {'drain': {'from_s': 20, 'W': 92}}, 660)]; assert abs(x.W-92) < 1 and x.on and x.held < 1 and not fit(x) and bay(x)[0] == 'battery', (x.W, x.held)
out.append(f'lasting drain of 92 W: after 600 s in the bay still {x.W:.0f} W, request refused: "{bay(x)[1]}"')

# 3. A load that only shows while driving (a dragging brake): ten minutes in the bay do not clear it; driving without it does
x = Load(); [None for _ in trip(x, {'drain': {'from_s': 5, 'W': 160, 'driving_only': True}}, 660)]; assert x.W < 1 and abs(x.held-160) < 5 and x.on and not fit(x), (x.W, x.held); why = bay(x)[1]
[None for _ in trip(x, {}, 690, False, drive=690, start=660)]; assert x.held < 1 and x.W < 5, (x.held, x.W); [None for _ in trip(x, {}, 740, False, drive=690, start=690)]; assert not x.on and fit(x)
out.append(f'load only while driving, 160 W: after 600 s in the bay still held ("{why}"); gone after 30 s of driving without it')

# 4. It comes back: counted, the margin fades more slowly each time and never exceeds its cap
x = Load(); marks = []
for n in range(3):
    [None for _ in trip(x, {'drain': {'from_s': n*200+20, 'until_s': n*200+70, 'W': 160}}, (n+1)*200, start=n*200, drive=n*200+60)]; marks.append((x.times, round(x.guard_kJ, 2))); assert not x.on and fit(x), marks
assert [m[0] for m in marks] == [1, 2, 3] and marks[0][1] < marks[1][1] < marks[2][1] <= C['guard_max_kJ'], marks
out.append(f'coming back three times: margin 130 s after each one {marks[0][1]}, {marks[1][1]}, {marks[2][1]} kJ (cap {C["guard_max_kJ"]} kJ), robot free for work every time')

# 5. No readings: nothing fades, the robot does not bid, and it is measured again afterwards
x = Load(); [None for _ in trip(x, {'drain': {'from_s': 20, 'until_s': 70, 'W': 92}, 'no_meter': {'from_s': 65, 'until_s': 365}}, 364)]; assert x.lost and abs(x.W-92) < 2 and x.now >= 90 and bay(x)[0] == 'meter', (x.W, x.now); held = x.now; why = bay(x)[1]
[None for _ in trip(x, {}, 420, start=364)]; assert not x.lost and not x.on and x.W < 1 and fit(x), x.W; y = Load(); [None for _ in trip(y, {'no_meter': {'from_s': 10}}, 30)]; assert y.lost and y.now == C['blind_W']
out.append(f'no readings for 300 s: still {held:.0f} W, "{why}"; ready 55 s after they are back. Without any fault before: {y.now:.0f} W assumed')

# 6. Noisy readings (5 W): no false alarm, no slow forgetting in the bay
rng = random.Random(1); noise = lambda: rng.gauss(0, 5); x = Load(); [None for _ in trip(x, {}, 660, noise=noise)]; assert abs(x.W) < 5 and x.held < 6 and fit(x), (x.W, x.held)
z = Load(); [None for _ in trip(z, {'drain': {'from_s': 5, 'W': 160, 'driving_only': True}}, 660, noise=noise)]; assert z.held > 145, z.held
out.append(f'noise of 5 W: without a fault {x.W:.1f} W and {x.held:.1f} W held; load only while driving still {z.held:.0f} of 160 W after 600 s in the bay')


# 7. The real robot class: no charger for a full robot, whatever it has to refuse; no start without readings; on the road it hands over at once; its own count stays below the real battery
def robot(pct, state='IDLE', **kw):
    sent, told = [], []; a = Agent('R01', pct, sent.append, lambda *x: None, lambda: None, told.append, names=('R01', 'R02', 'R03')); a.state = state; return a, sent, told


for pct, wants in ((80.0, 0), (79.0, 1), (55.0, 1)):
    a, sent, _ = robot(pct); a.low = True; [a.tick(i*DT) for i in range(1, 15)]; a.low = True; [a.tick(2+i*DT) for i in range(1, 9)]; assert bool(sum(m['type'] == 'charge' for m in sent)) == bool(wants), (pct, sent)
a, sent, _ = robot(90.0, 'RESERVED'); a.m = Mission(1, 'task', {'task': 'T01', 'version': 1, 'station': FAR, 'left_s': 9}, far, 0.0)
for i in range(1, 40):
    a.burn(4.0, 4.0, DT, False, False); a.tick(i*DT)
assert a.state == 'IDLE' and any(m.get('event') == 'ABORTED' for m in sent), 'without readings it must not set off'
for load_W, truth in ((0.0, None), (50.0, None)):
    a, sent, told = robot(70.0, 'BUSY'); m = a.m = Mission(1, 'task', {'task': 'T01', 'version': 1, 'station': FAR, 'left_s': 9}, far, 0.0); m.i, m.end, m.auth, m.busy, m.moved = 40, 200, 200, True, (0.0, 40); asked = None
    for i in range(1, 100):
        a.pose = (*map(float, far.xy[m.i]), float(far.yaw[m.i])); a.burn(5.0, 5.0+load_W*DT, DT, True, i*DT < 2); m.i = min(199, m.i+1); a.tick(i*DT); asked = asked or (i*DT if any(q.get('what') == 'HELP' for q in told) else None)
    assert asked and asked <= 2+C['gap_s']+1.3 and a.pct < a.real_pct, (asked, a.pct, a.real_pct)
out.append(f'real robot class: at 80 % it never asks for the charger; without readings it does not leave its bay; on the road it asks for a substitute {asked-2:.1f} s after the last reading; its own count ({a.pct:.1f} %) stays below the real battery ({a.real_pct:.1f} %) with 50 W more than it knows of')
print(*('PASS: '+x for x in out), sep='\n')
