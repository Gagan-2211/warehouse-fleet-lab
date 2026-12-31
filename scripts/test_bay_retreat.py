#!/usr/bin/env python3
"""Geometry regression: an unhitched recovery preserves its reserved spur and returns lawfully."""
import numpy as np
from routes import FREE, G, against, bay_retreat, room, route

def check():
    # The helper was dispatched from this bay to a real W1 breakdown.
    old = route('CHG-07', ('TOW', 4.05, 11.2, 3.142), ())
    cutoff = 51
    mouth = old.sec[0][1]
    assert np.allclose(old.xy[cutoff], [12.948, 3.298], atol=.002)
    for h in (1, mouth-1, mouth, mouth+1, mouth+2, cutoff):
        r = route(old.key, h, 'home', ())
        assert r is not None and not r.stops
        assert np.array_equal(old.xy[:h+1], r.xy[:h+1])
        assert np.array_equal(old.yaw[:h+1], r.yaw[:h+1])
        returning = r.xy[h+1:]
        assert np.allclose(returning[0], old.xy[h]) and np.allclose(returning[-1], G[old.bay]['work'][:2])
        assert np.max(np.hypot(*np.diff(r.xy[h:], axis=0).T)) < .051
        assert min(room(returning,old.bay)) >= FREE and not against(returning)
        assert not any(r.gates[h:]) and np.all(np.diff(r.t) >= 0)
    # This is not a general reverse-across-traffic route. Refuse once well outside
    # the bay spur, after pickup, or if the hub names this spur/junction as closed.
    assert bay_retreat(old, 130, ()) is None and bay_retreat(old, old.stops[0][0], ()) is None
    assert bay_retreat(old, cutoff, ('J-HB',)) is None and bay_retreat(old, cutoff, ('CHG-07',)) is None
    # Use of the alternate must not bypass shared hazards on the home segment.
    from market import Agent
    a = Agent('R07',80,None,None,None)
    a.hazards.merge({'id':'TILE-91','kind':'tile','state':'active','box':[12.9,1.9,13.1,2.1], 'version':1, 't':0, 'expires':1000})
    r = route(old.key,cutoff,'home',())
    assert a.hits(r,cutoff) is not None
    assert a.around(lambda c:route(old.key,cutoff,'home',c),cutoff) is None
    print('PASS: six legal cuts preserve prefix, dock pose, clearance and lane direction; lane, closure, pickup and tile guards reject unsafe retreats.')

if __name__ == '__main__':
    check()
