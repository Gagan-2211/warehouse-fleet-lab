#!/usr/bin/env python3
"""Fits the waiting model (config/waiting.json) on TRAINING streams with point robots and says how well it holds on other training streams that were not fitted. No evaluation seed is used here.
typical = least squares for the way out and the way home, no negative weights. worst = the total wait that only 2.5 % exceed (quantile regression), times a safety factor from Gazebo.
usage: calibrate_waiting.py [ROUNDS]   each round plays the streams with the model of the round before, because the model changes who drives when. Writes results/offline/waiting_fit.json"""
import json
import os
import subprocess
import sys
import time
from multiprocessing import Pool

import numpy as np
from scipy.optimize import linprog, nnls

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); FIT, CHECK = range(301, 319), range(319, 325); Q = .975; FACTOR = 1.25      # FACTOR: waits in Gazebo spread wider than with point robots


def one(job):
    """One training stream: rows of (inputs, seconds still waited afterwards on the way out, on the way home, in total)."""
    import scenarios
    import sim
    kind, seed = job; c = scenarios.load(f'{kind}_{seed}'); study = []; sim.play(c['tasks'], c['battery'], ('cost', 'nearest')[seed % 2], seed=seed, study=study, limit=1500); return seed, study


def fit(rows):
    x = np.array([r[4] for r in rows]); w = np.array([r[5] for r in rows]); total = x.sum(1); total[:, 0] = 1; n = len(w); home = x[:, 0, 0] == 0      # after the station all waiting is on the way home
    late, _ = nnls(x[home, 1], w[home]); early = x[~home]; both, _ = nnls(np.r_[early[:, 0]+early[:, 1]], w[~home]); typical = (len(w[home])*late+len(w[~home])*both)/n
    r = linprog(np.r_[np.zeros(4), np.full(n, Q), np.full(n, 1-Q)], A_eq=np.c_[total, np.eye(n), -np.eye(n)], b_eq=w, bounds=[(0, None)]*(4+2*n), method='highs'); assert r.success, r.message
    return typical, r.x[:4]


def judge(rows, typical, worst):
    x = np.array([r[4] for r in rows]); w = np.array([r[5] for r in rows]); total = x.sum(1); total[:, 0] = 1; mean = np.maximum(0, x@typical).sum(1); top = np.maximum(mean, total@worst); first = np.array([r[3] == 0 for r in rows])
    return {'forecasts': len(w), 'trips': int(first.sum()), 'waited_mean_s': round(float(w[first].mean()), 1), 'phase4_estimate_mean_s': round(float(x[first, :, 1].sum(1).mean()), 1), 'typical_mean_s': round(float(mean[first].mean()), 1), 'worst_mean_s': round(float(top[first].mean()), 1), 'exceeded_pct': round(100*float((w > top).mean()), 2), 'exceeded_at_start_pct': round(100*float((w > top)[first].mean()), 2)}


if __name__ == '__main__':
    if sys.argv[1:2] == ['--one']:
        out = [one((k, s)) for k, s in [a.split(':') and (a.split(':')[0], int(a.split(':')[1])) for a in sys.argv[2:]]]; print(json.dumps(out)); sys.exit()
    t = time.time(); log = []
    for n in range(int(sys.argv[1]) if len(sys.argv) > 1 else 2):
        jobs = [f'{k}:{s}' for s in [*FIT, *CHECK] for k in ('congested', 'light')]; run = [subprocess.Popen([sys.executable, __file__, '--one', *jobs[i::10]], stdout=subprocess.PIPE, text=True) for i in range(10)]; data = [x for p in run for x in json.loads(p.communicate()[0].splitlines()[-1])]      # fresh processes: they read the new waiting.json
        a, b = ([r for s, study in data if s in part for r in study] for part in (FIT, CHECK)); typical, worst = fit(a); worst = worst*FACTOR
        json.dump({'typical': [round(float(v), 4) for v in typical], 'worst': [round(float(v), 4) for v in worst], 'inputs': ['constant s', 'phase 4 estimate', 'others x driving time / 100 s', 'others x gates left'], 'note': f'fitted by scripts/calibrate_waiting.py on training seeds {FIT[0]}-{FIT[-1]}; worst = {Q:.1%} of the waits x {FACTOR}'}, open(ROOT+'/config/waiting.json', 'w'), indent=1)
        log.append({'round': n+1, 'typical': typical.round(3).tolist(), 'worst': worst.round(3).tolist(), 'fitted': judge(a, typical, worst), 'checked': judge(b, typical, worst)}); print(round(time.time()-t), 's', json.dumps(log[-1]), flush=True)
    json.dump({'training_seeds': [*FIT], 'checked_on_seeds': [*CHECK], 'rounds': log}, open(ROOT+'/results/offline/waiting_fit.json', 'w'), indent=1)
