#!/usr/bin/env python3
"""The referee's notebook: true poses, contacts and machine load. usage: record.py RUN_DIR R01,R02,...   (stops on SIGINT)
Nothing it reads goes back to the robots. It also notes who else listens to the /truth topics; that list has to stay empty."""
import csv
import json
import math
import os
import re
import signal
import struct
import sys
import time

import psutil
import rclpy
from gazebo_msgs.msg import ContactsState
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock

from serve import serve

out, names = sys.argv[1], sys.argv[2].split(','); rclpy.init(signal_handler_options=SignalHandlerOptions.NO); node = rclpy.create_node('referee')
truth_f = open(out+'/truth.csv', 'w', newline=''); truth = csv.writer(truth_f); truth.writerow(['t', 'robot', 'x', 'y', 'z', 'yaw', 'speed'])
hits = open(out+'/contacts.jsonl', 'w', buffering=1); load_f = open(out+'/load.csv', 'w', newline='', buffering=1); load = csv.writer(load_f); load.writerow(['wall', 't', 'memory_mb', 'free_mb', 'cpu_percent'])
NAMES = re.compile(rb'([\w-]+::[\w-]+::[\w-]+)\0.{4,7}?([\w-]+::[\w-]+::[\w-]+)\0', re.S)       # collision1_name and collision2_name, one right after the other
QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)               # 2 s of samples, so none is lost while machine() adds up the memory
sec = lambda s: s.sec+s.nanosec*1e-9; clock = [0.0]; heard = {n: 0 for n in names}; spies = set(); boss = psutil.Process(os.getppid()); start = time.time()


def pose(n, m):
    p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
    truth.writerow([f'{sec(m.header.stamp):.3f}', n, f'{p.x:.4f}', f'{p.y:.4f}', f'{p.z:.4f}', f'{math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)):.4f}', f'{math.hypot(v.x, v.y):.3f}'])


def contact(n, raw):
    """Takes the names straight from the message bytes: unpacking a message full of contacts costs rclpy 5 ms, and eight robots in contact send 400 a second."""
    heard[n] += 1                                   # proves the sensor is alive even when nothing is touched
    frame, = struct.unpack_from('<I', raw, 12); count, = struct.unpack_from('<I', raw, 16+(frame+3)//4*4)
    if count:
        found = NAMES.findall(raw); t, ns = struct.unpack_from('<iI', raw, 4)
        if len(found) != count:                     # a name of an unusual form: unpack after all
            found = [(s.collision1_name.encode(), s.collision2_name.encode()) for s in deserialize_message(raw, ContactsState).states]
        for a, b in sorted(set(found)):
            hits.write(json.dumps({'t': round(t+ns*1e-9, 3), 'robot': n, 'a': a.decode(), 'b': b.decode()})+'\n')


def machine():
    """Memory of everything this run started (shared pages counted once), free memory and total CPU load."""
    kb = 0
    for q in [boss, *boss.children(recursive=True)]:
        try:
            kb += next(int(ln.split()[1]) for ln in open(f'/proc/{q.pid}/smaps_rollup') if ln.startswith('Pss:'))
        except (OSError, StopIteration):
            pass
    load.writerow([f'{time.time()-start:.2f}', f'{clock[0]:.2f}', round(kb/1024), round(psutil.virtual_memory().available/2**20), psutil.cpu_percent()]); truth_f.flush()
    for n in names:
        for t in ('pose', 'contacts'):
            spies.update(f'{i.node_namespace}/{i.node_name}'.replace('//', '/') for i in node.get_subscriptions_info_by_topic(f'/truth/{n}/{t}') if i.node_name != 'referee')


for n in names:
    node.create_subscription(Odometry, f'/truth/{n}/pose', lambda m, n=n: pose(n, m), QOS)
    node.create_subscription(ContactsState, f'/truth/{n}/contacts', lambda m, n=n: contact(n, m), QOS, raw=True)
node.create_subscription(Clock, '/clock', lambda m: clock.__setitem__(0, sec(m.clock)), qos_profile_sensor_data); node.create_timer(2.0, machine)
stop = []; signal.signal(signal.SIGINT, lambda *_: stop.append(1))                 # only note the signal; an exception could hit rclpy in the middle of a message
ex = SingleThreadedExecutor(); ex.add_node(node)
while not stop:
    serve(ex, .02)
for f in (truth_f, hits, load_f):
    f.close()
json.dump({'contact_messages': heard, 'other_listeners_on_truth': sorted(spies)}, open(out+'/referee.json', 'w'), indent=1)
