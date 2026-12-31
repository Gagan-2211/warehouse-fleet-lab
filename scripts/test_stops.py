#!/usr/bin/env python3
"""Does everything end cleanly? After a run has ended: nothing it started is left, its ports are free, no process crashed while closing. Adds one line to results/stops.jsonl.
usage: test_stops.py after RUN          called by series.sh right after a run that ended by itself
       [SCENARIO=integration_day] test_stops.py ctrlc SECONDS...   starts eight robots without a window, with the dashboard, and presses Ctrl-C so many seconds after they are ready (0: while they are still being started)"""
import json
import os
import re
import signal
import socket
import sys
import time

from check_launcher import ROOT, left, start, wait_for


def free(port):
    with socket.socket() as s:
        return s.connect_ex(('127.0.0.1', port)) != 0


def shutdown_log(ros):
    """All started children must have exact PID-matched normal exits; no escalation or hidden forced cleanup."""
    started = re.findall(r'\[INFO\] \[([^]]+)\]: process started with pid \[(\d+)\]', ros)
    finished = re.findall(r'\[INFO\] \[([^]]+)\]: process has finished cleanly \[pid (\d+)\]', ros)
    gone = sorted(set(started)-set(finished)); extra=sorted(set(finished)-set(started))
    bad = [x for x in ros.splitlines() if re.search(r'failed to terminate|process has died|SIGKILL|InvalidHandle|Cannot shutdown a ROS adapter', x)]
    clean = bool(started) and len(started)==len(set(started)) and len(finished)==len(set(finished)) and not gone and not extra and not bad
    return {'strict_clean': clean, 'started': len(started), 'normal_exits': len(finished), 'missing_normal_exits': gone, 'unexpected_exits': extra, 'escalation_or_fault_lines': bad}


def note(run, how, took=None):
    ros = open(f'{ROOT}/results/{run}/launch.log', errors='replace').read(); died = re.findall(r'\[([\w.-]+)\]: process has died .*?exit code (-?\d+)', ros); rest = left(); ports = {p: free(p) for p in (11492, 8090)}
    r = {'run': run, 'how': how, 'clean': not died and not rest and all(ports.values()) and shutdown_log(ros)['strict_clean'], 'left_running': rest, 'ports_free': ports, 'crashed_or_killed': died, 'process_exit_audit': shutdown_log(ros), 'ended_normally': ros.count('finished cleanly'), 'controllers_ended': len(re.findall(r'\[lane_controller-\d+\]: process has finished cleanly', ros)), 'stop_took_s': took, 'at': time.strftime('%H:%M:%S')}
    open(ROOT+'/results/stops.jsonl', 'a').write(json.dumps(r)+'\n'); print(r); return r['clean']


if __name__ == '__main__':
    if sys.argv[1] == 'after':
        time.sleep(1); sys.exit(not note(sys.argv[2], 'ended by itself'))
    ok = True; what = os.environ.get('SCENARIO', 'congested_1')
    for i, s in enumerate(map(float, sys.argv[2:])):
        name = f"gate_a/ctrlc_{time.strftime('%H%M%S')}"; p, log = start('ctrlc', f' --headless --scenario {what} --name {name}'); up = wait_for('READY' if s else f'scenario {what}', log, p, 300); time.sleep(s or 25); t = time.time(); os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(40)
        except Exception:
            pass
        took = round(time.time()-t, 1); time.sleep(1); ok &= note(name, f"Ctrl-C {f'{s:.0f} s after the robots were ready' if s else 'while the robots were being started'}"+('' if up else ', NOT READY'), took)
    sys.exit(not ok)
