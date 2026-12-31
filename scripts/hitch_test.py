#!/usr/bin/env python3
"""Does the drawbar work in Gazebo's physics? Two robots of the fleet on road S2, no Nav2, about one minute. usage (after sourcing scripts/env.sh and install/setup.bash): hitch_test.py OUT_DIR [--break N] [--turned DEGREES]
--turned: how the broken robot is turned; above 90 degrees it is pulled at its back.
Refusals first (too far, wheels not released), then: couple, 4 m straight and a 90 degree bend of 0.8 m radius into the repair loop at 0.2 m/s, let go, the towed robot drives itself again.
After letting go, the towed robot has to drive as told again: distance, turn and top speed are compared with the command, also if the drawbar opens on the way (--break 30.5).
The tower steers by its own wheel odometry. True poses are read for the evaluation only. Writes OUT_DIR/hitch.json."""
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist

import make_run as M

out = os.path.abspath(sys.argv[1]); os.makedirs(out, exist_ok=True); limit = sys.argv[sys.argv.index('--break')+1] if '--break' in sys.argv else '400'; T, V = 'R07', 'R05'; Y = 6.55; TURNED = float(sys.argv[sys.argv.index('--turned')+1]) if '--turned' in sys.argv else 0.0; BACK = -1 if abs(TURNED) > 90 else 1; _w = math.radians(TURNED); START = {T: (12.72, Y+.015, 1.0), V: (12.35-.35*BACK*math.cos(_w), Y-.35*BACK*math.sin(_w), TURNED)}       # 2 cm too far, 1.5 cm aside, 1 degree turned: about what localisation gives
for n in START:
    M.mesh(n, tuple(M.CFG['robots'][n]['colour']))
w = open(M.ROOT+'/world/worlds/warehouse.world').read(); i = w.rindex('</world>')
open(out+'/run.world', 'w').write(w[:i]+''.join(M.robot(n, p) for n, p in START.items())+f'\n<plugin name="tow" filename="{M.ROOT}/install/lib/fleet_control/libtow.so"><log>{out}/tow.csv</log><break_N>{limit}</break_N></plugin>\n'+w[i:])
sim = subprocess.Popen(['gzserver', '--seed', '1', '-s', 'libgazebo_ros_init.so', out+'/run.world', '--ros-args', '--params-file', M.ROOT+'/config/shared.yaml'], stdout=open(out+'/gazebo.log', 'w'), stderr=subprocess.STDOUT, preexec_fn=os.setsid)
rclpy.init(); node = rclpy.create_node('hitch_test'); true, odom, state, said = {n: [] for n in START}, {n: None for n in START}, {n: None for n in START}, []
row = lambda m: (m.header.stamp.sec+m.header.stamp.nanosec*1e-9, m.pose.pose.position.x, m.pose.pose.position.y, 2*math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w), m.twist.twist.linear.x)
for n in START:
    node.create_subscription(Odometry, f'/truth/{n}/pose', lambda m, n=n: true[n].append(row(m)), qos_profile_sensor_data); node.create_subscription(Odometry, f'/{n}/odom', lambda m, n=n: odom.__setitem__(n, row(m)), qos_profile_sensor_data)
node.create_subscription(String, f'/{T}/hitch_state', lambda m: (state.__setitem__(T, json.loads(m.data)), said.append(state[T])), 50); drive = {n: node.create_publisher(Twist, f'/{n}/cmd_vel', 1) for n in START}; back = []; node.create_subscription(String, f'/{V}/hitch_state', lambda m: back.append(json.loads(m.data)), 50); hitch = node.create_publisher(String, f'/{T}/hitch', 10); free = node.create_publisher(Bool, f'/{V}/neutral', 10)


def spin(s=0.0, until=lambda: False, limit=90):
    t0, end = (odom[T] or (0,))[0], time.monotonic()+limit
    while time.monotonic() < end and not until() and (not s or (odom[T] or (0,))[0] < t0+s):
        rclpy.spin_once(node, timeout_sec=.02)


def ask(text):
    n = len(said); hitch.publish(String(data=text)); spin(until=lambda: len(said) > n, limit=5); return said[n] if len(said) > n else None


def go(n, v, w=0.0):
    c = Twist(); c.linear.x, c.angular.z = float(v), float(w); drive[n].publish(c)


def wrap(a):
    return (a+math.pi) % (2*math.pi)-math.pi


try:
    spin(until=lambda: all(odom.values()) and hitch.get_subscription_count() and free.get_subscription_count()); spin(1.0); R = {}; x0, y0, a0 = START[T][0], START[T][1], math.radians(START[T][2]); o0 = odom[T]
    R['refused_wheels_locked'] = ask('couple '+V); free.publish(Bool(data=True)); spin(.5); R['refused_unknown'] = ask('couple R99'); R['coupled'] = ask('couple '+V); at = {n: true[n][-1] for n in START}; ov = odom[V]
    # path of the tower: along the lane, bend into the repair loop, straight on
    xs = np.arange(x0, 16.8, .05); arc = np.linspace(0, math.pi/2, 26); P = np.r_[np.c_[xs, np.full(len(xs), Y)], np.c_[16.8+.8*np.sin(arc), Y-.8+.8*np.cos(arc)], np.c_[np.full(40, 17.6), np.linspace(5.7, 3.75, 40)]]; s = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]; v = 0.0; last = odom[T][0]; broken = False
    while time.monotonic() and (odom[T][0]-ov[0]) < 60:
        spin(until=lambda: odom[T][0] > last, limit=5); q = odom[T]; dt = q[0]-last; last = q[0]; c, k = math.cos(a0-o0[3]), math.sin(a0-o0[3]); dx, dy = q[1]-o0[1], q[2]-o0[2]; x, y, a = x0+c*dx-k*dy, y0+k*dx+c*dy, a0+q[3]-o0[3]
        j = int(np.hypot(*(P-(x, y)).T).argmin()); left = s[-1]-s[j]; v = min(v+.1*dt, .2, math.sqrt(2*.1*max(0, left-.02))+.01); g = P[min(len(P)-1, j+7)]
        if left < .06 or state[T]['state'] == 'broken':
            break
        go(T, v, 2*v*math.sin(wrap(math.atan2(g[1]-y, g[0]-x)-a))/max(.1, math.hypot(g[0]-x, g[1]-y)))
    go(T, 0); spin(1.5); end = {n: true[n][-1] for n in START}; oe = odom[V]; path = lambda n: np.array([r for r in true[n] if at[n][0] <= r[0] <= end[n][0]]); A, B = path(T), path(V); m = min(len(A), len(B)); d = np.hypot(A[:m, 1]-B[:m, 1], A[:m, 2]-B[:m, 2]); length = lambda q: float(np.hypot(*np.diff(q[::5, 1:3], axis=0).T).sum())
    off = lambda q: float(max((np.hypot(*(P-(r[1], r[2])).T).min() for r in q if r[1] > x0), default=0.0)); seen = [m for m in said if m['state'] == 'coupled' and at[T][0] <= m['t'] <= end[T][0]]; F = np.array([m['force_N'] for m in seen]); W = np.array([m['angle_deg'] for m in seen])
    R.update(state_at_end=state[T]['state'], towed_m=round(length(B), 2), towed_by_its_own_odometry_m=round(math.hypot(oe[1]-ov[1], oe[2]-ov[2]), 2), towed_straight_line_m=round(math.hypot(end[V][1]-at[V][1], end[V][2]-at[V][2]), 2), seconds=round(end[T][0]-at[T][0], 1), distance_m=[round(float(v), 4) for v in (d.min(), d.max())], body_gap_m=round(float(d.min())-2*M.R, 3),
             off_path_m={'tower': round(off(A), 3), 'towed': round(off(B), 3)}, largest_angle_deg=round(float(abs(W).max()), 1), force_N={'mean': round(float(F.mean()), 1), 'p95': round(float(np.percentile(F, 95)), 1), 'max': round(float(F.max()), 1)}, top_speed=round(float(np.percentile(B[:, 4], 98)), 3))

    def drive_as_told(n, v, w, s=3.0):
        a, t = true[n][-1], odom[n][0]; seen = len(true[n])
        while odom[n][0] < t+s:
            go(n, v, w); spin(.05)
        go(n, 0); spin(1.0); b = true[n][-1]; new = true[n][seen:]; turned = sum(wrap(q[3]-p[3]) for p, q in zip(new, new[1:]))
        return {'told': {'v': v, 'w': w, 's': round(s, 1)}, 'wanted_m': round(v*s, 3), 'driven_m': round((b[1]-a[1])*math.cos(a[3])+(b[2]-a[2])*math.sin(a[3]), 3), 'wanted_deg': round(math.degrees(w*s), 1), 'turned_deg': round(math.degrees(turned), 1), 'top_speed': round(max(abs(r[4]) for r in new), 3)}

    a = true[V][-1]; go(V, 0)
    if state[T]['state'] == 'coupled':
        R['released'] = ask('release'); free.publish(Bool(data=False))
    else:
        free.publish(Bool(data=False))                                           # the drawbar opened: motors back at once
    spin(2.0); b = true[V][-1]; R['tower_leaves'] = drive_as_told(T, .2, 0.0, 5.0); R['rolled_after_motors_back_m'] = round(math.hypot(b[1]-a[1], b[2]-a[2]), 3); R['drives_itself_again'] = [drive_as_told(V, .2, 0.0), drive_as_told(V, 0.0, .5), drive_as_told(V, -.2, 0.0)]
    good = R['rolled_after_motors_back_m'] < .1 and all(abs(q['driven_m']-q['wanted_m']) < .08 and abs(q['turned_deg']-q['wanted_deg']) < 9 and q['top_speed'] < abs(q['told']['v'])+.06 for q in R['drives_itself_again'])
    R['motors_again'] = next((m['why'] for m in reversed(back) if m['state'] == 'motors'), None); R['result'] = 'PASS' if good and R['coupled']['state'] == 'coupled' and (state[T]['state'] == 'broken') == (limit != '400') else 'FAIL'
    json.dump(R, open(out+'/hitch.json', 'w'), indent=1); print(json.dumps(R, indent=1))
finally:
    os.killpg(sim.pid, signal.SIGINT); sim.wait(20)
