#!/usr/bin/env python3
"""Do the four controllers of Phase 3 still work as before? usage: regress_control.py      writes results/metrics_check.json
1. control laws, solver and parameters are byte for byte those of Phase 3.  2. the controllers' own tests pass.  3. path errors of all finished Gazebo runs of this phase against Phase 3's comparison drives.
Limits, set at 09:35 on 26 Dec before looking at any of these figures: RMS error at most 0.5 cm above Phase 3's mean, largest error below 10 cm. Robots that tow, are towed or come from repair are left out."""
import collections
import glob
import hashlib
import json
import os
import subprocess

import metrics
from routes import ROOT

OLD = os.path.join(os.path.dirname(ROOT), 'warehouse_fleet_phase3'); RMS = {'pure_pursuit': (1.30, 1.42), 'stanley': (1.37, 1.44), 'lqr': (1.29, 1.30), 'mpc': (1.14, 1.29)}      # cm, the two missions of Phase 3's comparison (its ACCEPTANCE.md)
FILES = ('src/fleet_control/include/fleet_control/laws.hpp', 'src/fleet_control/src/mpc.cpp', 'config/controllers.yaml'); sha = lambda p: hashlib.sha256(open(p, 'rb').read()).hexdigest(); same = {f: sha(f'{OLD}/{f}') == sha(f'{ROOT}/{f}') for f in FILES}
b = subprocess.run([ROOT+'/install/lib/fleet_control/bench', 'check', ROOT+'/config/controllers.yaml'], capture_output=True, text=True); tests = b.stdout.count('PASS'); got = collections.defaultdict(list)
for p in sorted(glob.glob(ROOT+'/results/*/*/result.json')):
    d = os.path.dirname(p); g = d.split('/')[-2]
    if g in ('gate1', 'gate2', 'gate3', 'regression', 'heldout', 'demo'):
        out = {e.get(k) for e in map(json.loads, open(d+'/events.jsonl')) if e['event'] in ('COUPLED', 'DISABLED') for k in ('robot', 'other')}
        for k, r in metrics.run(d).items():
            if k not in out and r.get('lateral_rms_cm') is not None:
                got[r['controller'].lower().replace(' ', '_')].append((r['lateral_rms_cm'], r['lateral_max_cm'], os.path.basename(d), k, r['law_us'], r['cycle_us']))
table = {c: {'drives': len(v), 'rms_cm': round(sum(x[0] for x in v)/len(v), 2), 'largest_cm': max(x[1] for x in v), 'where': max(v, key=lambda x: x[1])[2:4], 'law_ms': {'mean': round(sum(x[4]['mean'] for x in v)/len(v)/1e3, 3), 'worst_p99': round(max(x[4]['p99'] for x in v)/1e3, 3)}, 'cycle_ms': {'mean': round(sum(x[5]['mean'] for x in v)/len(v)/1e3, 2), 'worst_p99': round(max(x[5]['p99'] for x in v)/1e3, 2)}, 'phase3_rms_cm': RMS[c]} for c, v in sorted(got.items())}
ok = all(same.values()) and b.returncode == 0 and len(table) == 4 and all(t['rms_cm'] <= sum(RMS[c])/2+.5 and t['largest_cm'] < 10 for c, t in table.items())
text = f"control laws, MPC solver and parameters identical to Phase 3: {'yes' if all(same.values()) else same}; {tests} self-tests {'passed' if not b.returncode else 'FAILED'}; path error RMS now against Phase 3: "+', '.join(f"{c.replace('_', ' ')} {t['rms_cm']:.2f} against {RMS[c][0]:.2f} to {RMS[c][1]:.2f} cm (largest {t['largest_cm']:.1f}, {t['drives']} drives)" for c, t in table.items())+'; computing time of one control step, mean and slowest 99 % value of any drive, of the 33 ms available: '+', '.join(f"{c.replace('_', ' ')} {t['cycle_ms']['mean']:.1f} and {t['cycle_ms']['worst_p99']:.1f} ms (the law alone {t['law_ms']['mean']:.3f} ms)" for c, t in table.items())
json.dump({'result': 'PASS' if ok else 'FAIL', 'text': text, 'files_same': same, 'self_tests': tests, 'controllers': table}, open(ROOT+'/results/metrics_check.json', 'w'), indent=1); print('PASS' if ok else 'FAIL', text)
