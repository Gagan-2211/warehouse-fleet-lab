#!/usr/bin/env python3
"""What the rest of a trip will still take: waiting and battery. Used for bids and, once a second, on the way.
Phase 4 predicted a mean wait of 11.6 s where 47 s came out, because it assumes that the others never have to wait themselves. That estimate is kept as ONE input; the numbers in
config/waiting.json turn it into a typical wait (for the price) and a wait that is hardly ever exceeded (for the battery). They were fitted on training runs only, see calibrate_waiting.py."""
import functools
import json

import numpy as np

from routes import ROOT, keyed, route
from traffic import S, near

SEP = 1.25; LEAD = 4.0             # m, traffic rule; s: a robot reserves floor about this long before it gets there
MODEL = json.load(open(ROOT+'/config/waiting.json'))


@functools.lru_cache(4000)
def conflicts(a, b):
    """Stretches of route b that touch each piece between two hold lines of route a: [(from, to, [(first, last), ..]), ..], in samples. a, b: route keys."""
    ra, rb = route(*a), route(*b); m = near(ra, rb, SEP)[0]; ga, gb, out, stops = ra.gates[::S], rb.gates[::S], [], [0]+[h for h in ra.holds if h > 0]
    for x, y in zip(stops, stops[1:]):
        hit = m[x//S:y//S+1].any(0) | np.isin(gb, [g for g in set(ga[x//S:y//S+1]) if g]); e = np.flatnonzero(np.diff(np.r_[0, hit, 0])); out.append((x, y, [(p*S, min(q*S, rb.last)) for p, q in zip(e[::2], e[1::2]-1)]))
    return out


def seen_ahead(r, others, service_s=0.0, speed=1.0, i=0, left=False):
    """Phase 4's estimate for the way from sample i on: [out, home] seconds. Every other robot is assumed to drive on without ever waiting itself."""
    plan, w = [], [0.0, 0.0]
    for o in others:
        q = route(*keyed(o['key'])); t = q.t-q.t[o['i']]
        if o['i'] <= q.station and not o['left']:
            t = t+np.where(np.arange(len(t)) > q.station, o['service_s'], 0)
        plan.append((conflicts(r.key, q.key), t, o['i']))
    for n, (a, b) in enumerate(zip([0]+[h for h in r.holds if h > 0], [h for h in r.holds if h > 0])):
        if b <= i:
            continue
        home = left or a >= r.station; now = (r.t[max(a, i)]-r.t[i])*speed+sum(w)+service_s*(home and not left); again = True
        while again:
            again = False
            for c, t, j in plan:
                for x, y in c[n][2]:
                    if y >= j and t[max(x, j)]-LEAD <= now < t[y]:
                        w[home] += float(t[y]-now); now = float(t[y]); again = True
    return w


def inputs(r, others, service_s, speed, i, left):
    """What the wait depends on, for [out, home]: a constant share, the old estimate, others on the road per 100 s of driving, gates still to pass."""
    w = seen_ahead(r, others, service_s, speed, i, left); at = max(i, r.station) if not left else i; rows = []
    for a, b, seen in ((i, r.station if not left else i, w[0]), (at if not left else i, r.last, w[1])):
        go = float(r.t[b]-r.t[a])*speed/100 if b > a else 0.0; gate = len(set(r.gates[a:b+1])-{''}) if b > a else 0; rows.append([float(b > a), seen, len(others)*go, len(others)*gate])
    return rows


def waiting(r, others, service_s=0.0, speed=1.0, i=0, left=False):
    """(typical wait on the way out, typical wait on the way home, wait for both together that is hardly ever exceeded), in seconds."""
    x = np.array(inputs(r, others, service_s, speed, i, left)); out, home = np.maximum(0, x@MODEL['typical']); total = x.sum(0); total[0] = 1; return float(out), float(home), float(max(out+home, total@MODEL['worst']))
