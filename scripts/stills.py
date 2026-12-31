#!/usr/bin/env python3
"""Saves native Gazebo pictures of a filmed run at its key moments. usage: stills.py RUN_DIR [...]   writes RUN_DIR/still_*.png, straight from the uncut film without any drawing on top"""
import csv
import json
import os
import subprocess
import sys

import numpy as np

# event, what it is called, seconds after it, how often at most, the camera has to look at this robot (or 'any')
MOMENTS = [('READY', 'start', 3, 1, 'any'), ('EXTRA LOAD', 'draws_too_much', 3, 1, 'robot'), ('LOAD GONE', 'load_is_gone', 3, 1, 'robot'), ('WAIT', 'waits_for_floor', 2, 1, 'robot'), ('ARRIVED', 'at_its_station', 2, 5, 'robot'), ('LOW', 'asks_for_a_handover', 1.5, 1, 'robot'), ('RELEASED', 'has_handed_over', 4, 1, 'robot'), ('CHARGE', 'recharges', 2, 3, 'any'), ('JOINT WORK', 'two_robots_work_together', 4, 2, 'robot'),
           ('HAZARD', 'sees_a_broken_tile', 3, 1, 'robot'), ('HAZARD cleared', 'floor_repaired', 3, 1, 'any'), ('REROUTED', 'new_way', 6, 1, 'any'), ('DISABLED', 'cannot_drive', 4, 2, 'robot'), ('IN FRONT', 'tower_in_front', .3, 2, 'robot'), ('COUPLED', 'coupled', 3, 2, 'robot'), ('COUPLED', 'towing', 22, 2, 'robot'), ('TOW BROKE', 'drawbar_open', 2, 1, 'robot'),
           ('DROPPED', 'at_the_repair_bay', 3, 2, 'any'), ('CHECK', 'health_check', 6, 2, 'any'), ('HEALTHY', 'back_in_service', 2, 2, 'any'), ('FAULT', 'out_of_service', 3, 2, 'any'), ('END', 'all_home', -1, 1, 'any')]


def moments(ev, shots):
    """(name, simulated time) in the order they happened. A moment about one robot counts only while the camera looks at that robot."""
    out, times = [], np.array([s[0] for s in shots])
    for what, name, after, most, who in MOMENTS:
        n = 0
        for e in ev:
            if e['event'] != what.split()[0] and e['event'] != what or what == 'HAZARD' and (e['kind'] == 'robot' or e['state'] != 'active') or what == 'HAZARD cleared' and (e['event'] != 'HAZARD' or e['kind'] == 'robot' or e['state'] != 'cleared') or n >= most:
                continue
            at = e['t']+after; view = shots[max(0, np.searchsorted(times, at, 'right')-1)] if len(shots) else (0, '', '', '')
            if who == 'any' or e['robot'] in view[1:] or e.get('id') in view[1:]:
                n += 1; out.append((at, f"{e['robot']}_{name}".strip('_')))
    return [(f'{i+1:02}_{name}', at) for i, (at, name) in enumerate(sorted(out))]


if __name__ == '__main__':
    for run in sys.argv[1:]:
        film = next((f for f in (run+'/uncut_recovered.mp4', run+'/uncut.mp4') if os.path.exists(f)), None); t = np.loadtxt(run+'/frames.csv', skiprows=1); fps = int(subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v', '-show_entries', 'stream=r_frame_rate', '-of', 'csv=p=0', film], capture_output=True, text=True).stdout.split('/')[0])
        jobs = [(f'{run}/still_{name}.png', subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-ss', f'{int(np.searchsorted(t, at))/fps:.3f}', '-i', film, '-frames:v', '1', f'{run}/still_{name}.png'])) for name, at in moments([json.loads(ln) for ln in open(run+'/events.jsonl')], [(float(r['t']), r['shot'], r['robot'], r['task']) for r in csv.DictReader(open(run+'/shots.csv'))]) if t[0] <= at <= t[-1]]
        print(*(f'{p}' for p, j in jobs if j.wait() == 0 and os.path.exists(p)), sep='\n')
