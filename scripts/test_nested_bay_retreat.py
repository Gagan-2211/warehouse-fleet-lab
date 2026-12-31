#!/usr/bin/env python3
"""Replay v14's exact native failure route keys, then exercise safety controls.

Geometry/route-planning evidence only, not a Gazebo physical test. R07 already
held 198 samples when its first home route was accepted. Newly sensed GATE-B
hazards shortened the reserved floor to sample 51 before the robot left its
own charging spur. v14 lost the Tow provenance when constructing the first Cut.
"""
import numpy as np
from routes import FREE, G, against, bay_retreat, room, route
from market import Agent

TOW_KEY = ('CHG-07', ('TOW', 4.053, 11.2, 3.142), ())
FUTURE_CUT = 198
SAFE_CUT = 51

def check():
    original = route(*TOW_KEY)
    prior = route(original.key, FUTURE_CUT, 'home', ())
    assert prior is not None and prior.spot is None and not prior.stops
    assert np.allclose(prior.xy[SAFE_CUT], [12.948, 3.298], atol=.002)
    direct = route(original.key, SAFE_CUT, 'home', ())
    rerouted = route(prior.key, SAFE_CUT, 'home', ())
    assert direct is not None
    assert rerouted is not None, 'native nested-Cut retreat regression'
    assert not rerouted.stops
    assert np.array_equal(prior.xy[:SAFE_CUT+1], rerouted.xy[:SAFE_CUT+1])
    assert np.array_equal(prior.yaw[:SAFE_CUT+1], rerouted.yaw[:SAFE_CUT+1])
    assert np.array_equal(direct.xy, rerouted.xy)
    assert np.array_equal(direct.yaw, rerouted.yaw)
    tail=rerouted.xy[SAFE_CUT+1:]
    assert np.allclose(tail[0], prior.xy[SAFE_CUT])
    assert np.allclose(tail[-1], G['CHG-07']['work'][:2])
    assert min(room(tail,'CHG-07')) >= FREE and not against(tail)
    assert not any(rerouted.gates[SAFE_CUT:])
    assert np.max(np.hypot(*np.diff(rerouted.xy[SAFE_CUT:], axis=0).T)) < .051
    assert np.all(np.diff(rerouted.t) >= 0)

    # Every old guard still rejects: outside its spur, a named closed bay or
    # junction, a coupled/post-hitch origin, and an ordinary non-recovery route.
    assert bay_retreat(prior, 130, ()) is None
    assert bay_retreat(prior, SAFE_CUT, ('J-HB',)) is None
    assert bay_retreat(prior, SAFE_CUT, ('CHG-07',)) is None
    assert bay_retreat(original, original.stops[0][0], ()) is None
    assert bay_retreat(route('CHG-07','RCV-1',()), SAFE_CUT, ()) is None
    # Must not interpret points generated after a previous splice as old spur.
    assert bay_retreat(rerouted, SAFE_CUT+1, ()) is None
    # Repeated reroutes can still retain the original untouched prefix.
    again=route(rerouted.key, SAFE_CUT, 'home', ())
    assert again is not None and np.array_equal(again.xy, rerouted.xy)

    # Six recorded gate tiles still block the gate-crossing plan; the guarded
    # own-bay retreat genuinely avoids them, without weakening obstacle tests.
    agent=Agent('R07',80,None,None,None)
    tiles=[[7.0,5.55,7.4,5.95],[7.6,5.55,8.0,5.95],[8.2,5.55,8.6,5.95],
           [11.4,5.55,11.8,5.95],[12.0,5.55,12.4,5.95],[12.6,5.55,13.0,5.95]]
    for n,box in enumerate(tiles,1):
        agent.hazards.merge({'id':f'TILE-{n}','kind':'tile','state':'active',
                            'box':box,'version':1,'t':0,'expires':1000})
    assert agent.hits(prior, SAFE_CUT) is not None
    assert agent.hits(rerouted, SAFE_CUT) is None
    assert agent.around(lambda c:route(prior.key, SAFE_CUT,'home',c),SAFE_CUT) is not None
    agent.hazards.merge({'id':'TILE-91','kind':'tile','state':'active',
                        'box':[12.9,1.9,13.1,2.1],'version':1,'t':0,'expires':1000})
    assert agent.hits(rerouted,SAFE_CUT) is not None
    assert agent.around(lambda c:route(prior.key,SAFE_CUT,'home',c),SAFE_CUT) is None
    print('PASS: observed v14 nested Cut(198)->Cut(51), repeated prefix cut, '
          'exact direct retreat equivalence, all six gate tiles and blocked-spur negative controls.')

if __name__ == '__main__':
    check()
