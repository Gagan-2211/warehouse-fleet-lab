#!/usr/bin/env python3
"""Starts the ROS processes of a whole fleet with the real launch file but without Gazebo, stops them all at once like Ctrl-C does, again and again, and counts how each process ended.
usage: test_fleet_stop.py N OUT.json [stock]      'stock': with ROS's own component container instead of ours. RUN=a run folder with eight robots. Own ROS domain, so a fleet that is running is not disturbed. First: source scripts/env.sh; source install/local_setup.bash"""
import collections
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); n, out, stock = int(sys.argv[1]), sys.argv[2], 'stock' in sys.argv[3:]; run = os.path.abspath(os.environ.get('RUN', ROOT+'/results/demo/shift')); ends, ups, t0 = collections.Counter(), 0, time.time(); lost = []
text = open(ROOT+'/launch/fleet.launch.py').read().replace('os.path.dirname(os.path.dirname(os.path.abspath(__file__)))', repr(ROOT)).replace("'gzserver', '--verbose', '--seed', context.launch_configurations['seed'], '-s', 'libgazebo_ros_init.so', os.path.join(run, 'run.world'), '--ros-args', '--params-file', shared", "'sleep', '999'"); assert 'gzserver' not in text
ours = "package='fleet_control', executable='container'"; assert ours in text; text = text.replace(ours, "package='rclcpp_components', executable='component_container_isolated'") if stock else text
shm = lambda: {f for f in os.listdir('/dev/shm') if f.startswith(('fastrtps_', 'sem.fastrtps_'))}
with tempfile.TemporaryDirectory() as tmp:
    f = tmp+'/fleet.launch.py'; open(f, 'w').write(text)
    for wave in range(n):
        first = shm(); log = f'{tmp}/{wave}.log'
        p = subprocess.Popen(['ros2', 'launch', f, 'run:='+run, 'sigterm_timeout:=15'], stdout=open(log, 'w'), stderr=subprocess.STDOUT, start_new_session=True, env={**os.environ, 'ROS_DOMAIN_ID': '97'}); t = time.time(); read = lambda: open(log, errors='replace').read()
        while time.time()-t < 60 and p.poll() is None and read().count("Managed nodes are active") < 9:      # eight robots and the map server
            time.sleep(.2)
        up = read().count('Managed nodes are active') >= 9; ups += up; time.sleep(.3*(wave % 4)); p.send_signal(signal.SIGINT)
        try:
            p.wait(40)
        except subprocess.TimeoutExpired:
            ends['launch hung'] += 1
        try:
            os.killpg(p.pid, signal.SIGKILL); ends['left running'] += 1
        except ProcessLookupError:
            pass
        x = read(); died = [d for d in re.findall(r'\[([\w.-]+)-\d+\]: process has died \[pid \d+, exit code (-?\d+)', x) if d[0] != 'sleep']; ends['ended normally'] += len(re.findall(r'process has finished cleanly', x)); ends.update(f'{a}: {b}' for a, b in died); [lost.append(x[-3000:]) for _ in (died or [1]*(not up))[:1] if len(lost) < 3]
        [os.remove('/dev/shm/'+g) for g in shm()-first if subprocess.run(['pgrep', '-x', 'gzserver'], stdout=subprocess.DEVNULL).returncode]      # another fleet's files are not ours to remove
bad = {k: v for k, v in ends.items() if k != 'ended normally'}
res = {'result': 'PASS' if not bad and ups == n else 'FAIL', 'container': 'component_container_isolated' if stock else 'fleet_control/container', 'stops_of_a_fleet': n, 'all_up_before_the_stop': ups, 'ends': dict(ends), 'seconds': round(time.time()-t0), 'last_words': lost}
json.dump(res, open(out, 'w'), indent=1); print({k: v for k, v in res.items() if k != 'last_words'}); sys.exit(res['result'] != 'PASS')
