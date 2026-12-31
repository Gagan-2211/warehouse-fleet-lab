#!/usr/bin/env python3
"""What a robot uses beyond its energy model. Without ROS; market.Agent keeps one Load and feeds it with every step of its SIMULATED power meter, on the road and in the bay.
Two things are kept apart: what the meter shows now, and a load that was last seen while driving and that standing still has not shown. Standing still proves nothing about a dragging brake, so that second part stays until the robot has driven without it."""
import yaml

from routes import ROOT

C = yaml.safe_load(open(ROOT+'/config/hub.yaml'))['load']


def injected(c, s, moving):
    """The made-up battery faults of one robot, s seconds after the start: (extra watts, does its power meter answer?). c: {'drain': one or several of {from_s, until_s, W, driving_only}, 'no_meter': one or several of {from_s, until_s}}"""
    def on(what):
        v = c.get(what) or []; return [x for x in ([v] if isinstance(v, dict) else v) if x['from_s'] <= s < x.get('until_s', 1e9)]
    return sum(x['W'] for x in on('drain') if moving or not x.get('driving_only')), not on('no_meter')


class Load:
    def __init__(self):
        self.W = 0.0                                                             # extra watts, averaged over about 10 s
        self.drove = self.stood = self.shown = 0.0                               # quick averages: while it last drove, while it last stood, and how much of the first the last stop has shown as well
        self.moving = self.on = self.told = False; self.peak = self.blind = 0.0; self.calm = 1e9; self.times = 0

    held = property(lambda self: max(0.0, self.drove-self.shown))                # seen while driving, never while standing: cannot be checked in the bay
    assumed = property(lambda self: max(self.W, self.drove if self.moving else self.stood, C['blind_W']))      # without a reading: the last one, also if the average had not caught up with it
    now = property(lambda self: self.assumed if self.lost else self.W)
    lost = property(lambda self: self.blind > C['gap_s'])
    guard_kJ = property(lambda self: min(C['guard_max_kJ'], self.peak*C['react_s']/1e3)*.5**(self.calm/C['fade_s']/max(1, self.times)))      # for the worst case of a bid: the fault comes back and has to be noticed again

    def read(self, power, model, moving, dt):
        """One reading in watts, None if the meter does not answer. Returns what is worth a line in the log: (event, details) or None."""
        if power is None:                                                        # nothing is learned, so nothing is cleared
            was, self.blind = self.lost, self.blind+dt; return ('NO READING', {'extra_W': round(self.now)}) if self.lost and not was else None
        back = self.lost; self.blind = 0.0; x = power-model; self.W += (x-self.W)*min(1.0, dt/C['smooth_s']); a = min(1.0, dt/C['raw_s'])
        if moving:
            if not self.moving:                                                  # sets off: starts from what the stop showed at its end
                self.drove = self.shown = self.stood
            self.drove += (x-self.drove)*a; self.shown = min(self.shown, self.drove)      # a load that is always there cannot be larger than all of it
        else:
            self.stood += (x-self.stood)*a; self.shown = max(self.shown, self.stood)
        q = self.drove if moving else self.stood                                 # Phase 6.1: the quick average decides, not the single reading, so that a noisy meter does not raise the alarm. A load of 30 W is seen 0.7 s later than before, one of 100 W 0.2 s
        self.moving = moving; self.calm = 0.0 if q > C['alarm_W'] else self.calm+dt*(self.held < C['alarm_W'])
        if q > C['alarm_W']:
            new, self.on, self.told = not self.on, True, False; self.times += new; self.peak = max(self.peak, q)
            if new:
                return 'EXTRA LOAD', {'extra_W': round(x), 'seen': 'driving' if moving else 'standing', 'times': self.times}
        elif self.on and max(self.W, self.held) < C['alarm_W'] and self.calm > C['clear_s']:
            self.on = False; return 'LOAD GONE', {'measured': 'driving' if moving else 'standing', 'margin_kJ': round(self.guard_kJ, 2)}
        elif self.on and not self.told and not moving and self.held >= C['alarm_W'] and self.W < C['alarm_W']:
            self.told = True; return 'NEEDS CHECK', {'held_W': round(self.held), 'why': 'only seen while driving, standing still cannot tell'}
        return ('READING BACK', {}) if back else None
