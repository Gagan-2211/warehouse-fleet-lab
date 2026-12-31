#!/usr/bin/env python3
"""How well did each robot follow its path? Reads the control logs, the referee's true poses and result.json of a run. usage: metrics.py RUN_DIR [...]   writes RUN_DIR/metrics.json
       metrics.py --selftest
Tracking figures count forward lane driving only: reversing and turning on the spot use the same shared code for all four controllers.

ENERGY PROXY (a calculation, not a measurement of electrical energy), from the robot's own wheel odometry:
  E = integral of P_IDLE + ( C_ROLL * m*g/2 * (|v_left| + |v_right|) + max(0, d/dt(m v^2/2 + I w^2/2)) ) / EFFICIENCY
Mass and inertia are those of the simulated robot; P_IDLE, C_ROLL and EFFICIENCY are plausible assumed values, the same for every robot."""
import csv
import json
import math
import os
import sys

import numpy as np

MASS, INERTIA, TRACK = 48.3+2*1.82, 1.9, .4044      # kg, kg m2, m between the wheels (scripts/make_run.py)
P_IDLE, C_ROLL, EFFICIENCY = 40.0, .015, .7          # W for computers and lidar, rolling resistance, motor and gear: assumptions
wrap = lambda a: (a+math.pi) % (2*math.pi)-math.pi


def energy(t, v, w):
    """Joules by the proxy above, for samples of time, speed and turning rate."""
    dt = np.diff(t); a, b = (v[1:]+v[:-1])/2, (w[1:]+w[:-1])/2; roll = C_ROLL*MASS*9.81/2*(abs(a-b*TRACK/2)+abs(a+b*TRACK/2)); speedup = np.maximum(0, np.diff(MASS*v**2/2+INERTIA*w**2/2))
    return float((P_IDLE*dt+(roll*dt+speedup)/EFFICIENCY).sum())


def robot(c, truth, res, who):
    """c = columns of control_R0x.csv, truth = t, x, y, yaw rows of the referee."""
    q = truth[np.r_[True, np.diff(truth[:, 0]) > 0]]; at = lambda k: np.interp(c['t'], q[:, 0], np.unwrap(q[:, 3]) if k == 3 else q[:, k]); m = c['mode'] == 'track'; x, y, yaw = (at(k)[m] for k in (1, 2, 3)); th = c['ref_th'][m]
    lat = -np.sin(th)*(x-c['ref_x'][m])+np.cos(th)*(y-c['ref_y'][m]); head = np.degrees(wrap(yaw-th)); rms = lambda a: float(np.sqrt(np.mean(a**2))); t = c['t']; near = np.r_[False, np.diff(t) < .1]; dw, dv = np.r_[0, np.diff(c['cmd_w'])], np.r_[0, np.diff(c['cmd_v'])]; s = m & near & np.r_[False, m[:-1]]; dt = np.r_[1, np.diff(t)][s]
    drive = abs(c['cmd_v'])+abs(c['cmd_w']) > 1e-3; moved = float((abs(c['odom_v'])[1:]*np.diff(t)*(np.diff(t) < .1)).sum()); E = energy(t[near | True], c['odom_v'], c['odom_w'])
    return {**who, 'lateral_rms_cm': round(100*rms(lat), 2), 'lateral_max_cm': round(100*float(abs(lat).max()), 2), 'heading_rms_deg': round(rms(head), 2), 'heading_max_deg': round(float(abs(head).max()), 2),
            'seen_lateral_rms_cm': round(100*rms(c['ey'][m]), 2), 'seen_lateral_max_cm': round(100*float(abs(c['ey'][m]).max()), 2), 'seen_heading_rms_deg': round(math.degrees(rms(c['eth'][m])), 2),      # against the robot's own estimate: what the controller itself is responsible for
            'arrival_error_cm': {k: round(100*res[k]['error_m'], 1) for k in ('at_station', 'at_bay') if 'error_m' in res[k]}, 'arrival_error_deg': {k: res[k]['error_deg'] for k in ('at_station', 'at_bay') if 'error_deg' in res[k]},
            'mission_s': res['at_bay'].get('t'), 'driving_s': round(float((np.diff(t)*drive[1:]*(np.diff(t) < .1)).sum()), 1), 'tracking_s': round(float(m.sum()*np.median(np.diff(t))), 1), 'waited_s': res['waited_s'], 'waits': res['waits'], 'distance_m': round(moved, 1), 'mean_tracking_speed': round(float(c['odom_v'][m].mean()), 3),
            'energy_proxy_kJ': round(E/1e3, 2), 'steering_acc_rms': round(rms(dw[s]/dt), 3), 'acceleration_rms': round(rms(dv[s]/dt), 3), 'steering_travel_rad_per_m': round(float(abs(dw[s]).sum()/max(.1, moved)), 3),
            'clearance_m': res['transit_clearance_m'], 'closest_solid': res['closest_solid'], 'contacts': res['contacts'], 'localisation_error_m': res['localisation_error_m'],
            'law_us': {'mean': round(float(c['law_us'][m].mean()), 1), 'p99': round(float(np.percentile(c['law_us'][m], 99)), 1), 'max': round(float(c['law_us'][m].max()), 1)}, 'cycle_us': {'mean': round(float(c['cycle_us'].mean()), 1), 'p99': round(float(np.percentile(c['cycle_us'], 99)), 1), 'max': round(float(c['cycle_us'].max()), 1)},
            'control_steps': int(m.sum()), 'solver_problems': int((c['status'][m] > 0).sum()), 'iterations': {'mean': round(float(c['iters'][m].mean()), 1), 'max': int(c['iters'][m].max())}, 'steps_slowed_by_obstacle': int((c['clear'][m] >= 0).sum()), 'steps_per_simulated_s': round(1/float(np.median(np.diff(t))), 1)}


def load(path):
    rows = list(csv.DictReader(open(path))); return {k: np.array([r[k] for r in rows]) if k == 'mode' else np.array([float(r[k]) for r in rows]) for k in rows[0]}


def run(d):
    res = json.load(open(d+'/result.json')); chosen = json.load(open(d+'/controllers.json')); T, out = {}, {}
    for r in csv.DictReader(open(d+'/truth.csv')):
        T.setdefault(r['robot'], []).append([float(r[k]) for k in ('t', 'x', 'y', 'yaw')])
    for k, c in chosen.items():
        if os.path.exists(f'{d}/control_{k}.csv') and len(open(f'{d}/control_{k}.csv').readlines()) > 1:      # a robot that stayed in its bay has no control steps
            out[k] = robot(load(f'{d}/control_{k}.csv'), np.array(T[k]), res['robots'][k], {'controller': c['controller'], 'parameters': c['parameters']})
    json.dump({'run': os.path.basename(d.rstrip('/')), 'result': res['result'], 'why': res['why'], 'real_time_factor': res['real_time_factor'], 'robots': out}, open(d+'/metrics.json', 'w'), indent=1); return out


if __name__ == '__main__':
    if sys.argv[1] == '--selftest':                  # a made-up drive along y = 0 with a known offset, and an energy sum that can be checked by hand
        t = np.arange(0, 20, 1/30); n = len(t); z = np.zeros(n); c = {k: z.copy() for k in ('t goal s ref_x ref_y ref_th ref_kappa ref_v x y yaw ey eth cmd_v cmd_w odom_v odom_w law_us cycle_us iters status clear').split()}; c.update(t=t, ref_x=.5*t, cmd_v=z+.5, odom_v=z+.5, clear=z-1, mode=np.array(['track']*n))
        goal = {'error_m': .01, 'error_deg': 1, 't': 20}; r = robot(c, np.c_[t, .5*t, z+.03, z+math.radians(2)], {'at_station': goal, 'at_bay': goal, 'waited_s': 0, 'waits': 0, 'transit_clearance_m': 1, 'closest_solid': '', 'contacts': 0, 'localisation_error_m': 0}, {})
        hand = (P_IDLE+C_ROLL*MASS*9.81*.5/EFFICIENCY)*t[-1]/1e3; print(r['lateral_rms_cm'], r['heading_rms_deg'], r['energy_proxy_kJ'], round(hand, 2)); assert r['lateral_rms_cm'] == 3 and r['heading_rms_deg'] == 2 and abs(r['energy_proxy_kJ']-hand) < .01
        assert abs(energy(np.array([0, 1]), np.array([0, 1.]), np.zeros(2))-(P_IDLE+(C_ROLL*MASS*9.81*.5+MASS/2)/EFFICIENCY)) < 1e-6; print('self-test passed'); sys.exit()
    for d in sys.argv[1:]:
        for k, r in run(d).items():
            print(f"{os.path.basename(d.rstrip('/')):22} {k} {r['controller']:13} lateral {r['lateral_rms_cm']:5.2f} rms {r['lateral_max_cm']:5.2f} max cm (own view {r['seen_lateral_rms_cm']:.2f} / {r['seen_lateral_max_cm']:.2f})  heading {r['heading_rms_deg']:.2f} deg  {r['driving_s']:.0f} s driving  {r['energy_proxy_kJ']:.2f} kJ proxy  steering {r['steering_acc_rms']:.2f} rad/s2  clear {r['clearance_m']} m  law {r['law_us']['mean']:.0f} / {r['law_us']['max']:.0f} us  solver problems {r['solver_problems']}")
