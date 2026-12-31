#!/usr/bin/env python3
"""One robot's own program: a process of its own. usage: agent.py RUN_DIR R01
Decides with market.Agent whether to bid, what a task would cost, when it needs help and whether it helps others; drives with its own Nav2 FollowPath goals, works its own drawbar, and keeps its simulated battery.
It knows its own localisation and wheel odometry, the hub's messages on /fleet/robots, and what the other robots tell it on /fleet/peers. Every message to or from another robot is written to RUN_DIR/peers_R01.jsonl.
New in Phase 8: in a run with loads R01 also works its fork (payload.py); what it knows about a load comes from the fork, its deck and the rails of the place, on /R01/fork/state and /rails/PLACE.
New in Phase 7: on the last straight to a docking station its docking supervisor drives, not FollowPath (docking.py)."""
import json
import math
import os
import signal
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String, Header
from std_srvs.srv import Trigger
from localization_receiver import LocalizationReceiver

import market
from docking import Docking
from load import injected
from metrics import P_IDLE, energy
from payload import PAY, PLACES, aroused, rail_topic
from routes import DOCK
from serve import serve


class Body(Node):
    def __init__(self, k, pct, trouble, out, names, site, dock=False, loads=False):
        super().__init__('agent', namespace='/'+k, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.k, self.trouble = k, trouble; self.ex = SingleThreadedExecutor(); self.ex.add_node(self); self.localisation = LocalizationReceiver(k, out); self.up = self.started = False
        self.client = ActionClient(self, FollowPath, f'/{k}/follow_path'); self.stop = self.create_publisher(Twist, f'/{k}/cmd_vel_request', 1); self.drive_lease = self.create_publisher(Header, f'/{k}/drive_lease', 10); self.out = self.create_publisher(String, '/fleet/hub', 100)
        self.create_subscription(Odometry, f'/{k}/odom', self.odom, qos_profile_sensor_data)
        self.seq = 0; self.goal = self.pose = self.last = self.pending_drive = None; self.seen = 0.0; self.halt = 0.0; self.turned = 0.0; self.held = []
        self.peers = self.create_publisher(String, '/fleet/peers', 200); self.bar = self.create_publisher(String, f'/{k}/hitch', 5); self.loose = self.create_publisher(Bool, f'/{k}/neutral', 5); self.notes = open(f'{out}/peers_{k}.jsonl', 'w', buffering=1); self.coupling = None
        self.bot = market.Agent(k, pct, self.send, self.drive, self.brake, lambda m: self.peers.publish(String(data=json.dumps(m))), lambda c: self.bar.publish(String(data=c)), lambda on: self.loose.publish(Bool(data=on)), self.note, names, site, self.fork if loads and k in PAY['robots'] else None); self.create_subscription(String, '/fleet/robots', self.hear, 100)
        if self.bot.fork:                                                                           # loads: does this run have any? Only then is there a fork
            self.prongs = self.create_publisher(String, f'/{k}/fork/goal', 5); self.create_subscription(String, f'/{k}/fork/state', lambda m: self.bot.feel(json.loads(m.data), self.now()), 20)
            for p in PLACES:
                self.create_subscription(String, rail_topic(p), lambda m, p=p: self.bot.feel_rails(p, json.loads(m.data), self.now()), 20)
        self.create_subscription(String, '/fleet/peers', self.listen, 500); self.create_subscription(String, f'/{k}/hitch_state', self.hitched, 20)
        self.eye = Docking(self, k, lambda h: self.bot.on_dock(h, self.now()), trouble.get('dock_blind', ())) if dock and k in DOCK['robots'] else None      # dock: does this run have a docking station? Only then is there a camera

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    # --- messages
    def send(self, m):
        m = {**m, 'robot': self.k}
        if m['type'] == 'bid' and self.trouble.get('late_bids_s'):                                  # test: this robot answers too late
            self.held.append((self.now()+self.trouble['late_bids_s'], m)); return
        self.out.publish(String(data=json.dumps(m)))

    def hear(self, raw):
        self.started = self.started or self.now(); m = json.loads(raw.data)
        if m['type'] == 'award' and m['robot'] == self.k and self.trouble.get('dies_on_award'):      # test: the program crashes at the worst moment, without a word
            os._exit(9)
        self.bot.hear(m, self.now())

    def listen(self, raw):
        """A message from robot to robot. All of them share one topic; each robot takes what is addressed to it."""
        m = json.loads(raw.data)
        if m['to'] == self.k:
            self.bot.listen(m, self.now())

    def note(self, how, m):
        self.notes.write(json.dumps({'at': round(self.now(), 2), 'how': how, **m})+'\n')

    def hitched(self, raw):
        """The simulated drawbar reports its state now and then; only a change matters."""
        h = json.loads(raw.data)
        if h['state'] in ('coupled', 'open', 'broken', 'refused') and (h['state'] != self.coupling or h['state'] == 'refused'):
            self.coupling = h['state']; self.bot.on_hitch(h, self.now())

    def fork(self, slide, lift=0.0):
        """One order to the drives of the fork, repeated ten times a second. They hold still if none comes for 1 s, and after None at once."""
        self.prongs.publish(String(data='hold' if slide is None else f'{slide:.4f} {lift:.4f}'))

    def odom(self, m):
        """Every wheel odometry message is one step of the energy account."""
        x = (m.header.stamp.sec+m.header.stamp.nanosec*1e-9, m.twist.twist.linear.x, m.twist.twist.angular.z)
        if self.last and 0 < x[0]-self.last[0] < .5 and self.started:
            dt = x[0]-self.last[0]; J = P_IDLE*dt if self.bot.state == 'TOWED' else energy(*np.array([self.last, x]).T); moving = abs(x[1]) > .02 or abs(x[2]) > .05      # a towed robot's motors are off
            if self.bot.m and self.bot.m.towing:
                J = 2*J-P_IDLE*dt                                                                   # moves a second robot of the same weight
            if self.bot.fork and self.bot.state != 'TOWED':                                         # more weight to move, and the drives of the fork
                J = P_IDLE*dt+(J-P_IDLE*dt)*self.bot.weight+PAY['draw_W']*dt*bool(self.bot.m and self.bot.m.hand)
            extra, meter = injected(self.trouble, x[0]-self.started, moving); self.bot.burn(J, J+extra*dt, dt, moving, meter)
        self.last = x

    # --- driving
    def drive(self, m, end):
        """The newest authorized drive waits until an intentional brake hold ends."""
        if time.monotonic() < self.halt:
            # Do not send a fresh goal while the safety stop is publishing zeros
            # and accepted() would cancel it. A stopped docking may give back
            # ownership far faster than the 1.5 s halt period.
            self.pending_drive = (m, end, m.r.key, m.sec, m.rev) if math.isfinite(self.halt) else None
            return
        self.pending_drive = None
        self._send_drive(m, end)

    def resume_drive(self):
        if self.pending_drive is None or time.monotonic() < self.halt:
            return
        m, end, key, sec, rev = self.pending_drive
        self.pending_drive = None
        if self.bot.m is not m or self.bot.state in ('FAULT', 'DISABLED', 'TOWED', 'REPAIR') or self.bot.empty:
            return
        if not m.busy or m.result is not None:
            return
        if (m.end == end and m.r.key == key and m.sec == sec and m.rev == rev and
                m.i < end <= m.auth and (m.cap is None or end <= m.cap) and
                0 <= sec < len(m.r.sec) and end <= m.r.sec[sec][1] and
                (sec != m.r.dock or not (m.left or m.cancelled or m.finished or m.at is not None))):
            self._send_drive(m, end)
        else:
            # The queued goal was never sent. Let the market recompute its
            # current authorization, instead of counting a controller retry.
            m.busy, m.end = False, m.i

    def _send_drive(self, m, end):
        """Send the path up to sample `end`. A newer goal replaces the running one without stopping."""
        if m.sec == m.r.dock:
            self.bot.say('DOCK STARTED', task=m.task, version=m.version, station=m.station, attempt=m.docks+1)
            return self.eye.start(m)
        a, _, back = m.r.sec[m.sec]; g = FollowPath.Goal(); g.controller_id, g.goal_checker_id = ('BackOut', 'reverse_stop') if back else ('TowLane' if m.towing else 'FollowLane', 'stop_point'); g.path.header.frame_id = 'map'; g.path.header.stamp = self.get_clock().now().to_msg()
        for q in range(max(a, min(m.i-2, end-2)), end+1):
            p = PoseStamped(); p.header = g.path.header; p.pose.position.x, p.pose.position.y = map(float, m.r.xy[q]); w = float(m.r.yaw[q]); p.pose.orientation.z, p.pose.orientation.w = math.sin(w/2), math.cos(w/2); g.path.poses.append(p)
        self.seq += 1; n = self.seq; self.client.send_goal_async(g).add_done_callback(lambda f: self.accepted(n, m, f.result()))

    def accepted(self, n, m, h):
        def result(ok):
            if n == self.seq:
                m.result = ok
        if not h.accepted:
            return result(False)
        if n == self.seq:
            self.goal = h
        if time.monotonic() < self.halt:                                                            # sent just before the stop
            h.cancel_goal_async()
        h.get_result_async().add_done_callback(lambda f: result(f.result().status == GoalStatus.STATUS_SUCCEEDED))

    def brake(self):
        pending, self.pending_drive = self.pending_drive, None
        if pending is not None:
            m, end, _, _, _ = pending
            if self.bot.m is m and m.busy and m.end == end and m.result is None:
                # A deferred goal has no action result to wait for. Release
                # only this unsent goal so a new stop cannot strand a phantom.
                m.busy, m.end = False, m.i
        self.halt = time.monotonic()+1.5
        if self.goal:
            self.goal.cancel_goal_async()
        if self.eye:
            self.eye.stop('stopped by the fleet')

    def locate(self):
        """Same native AMCL/encoder composed map pose, independently serviced transport, original <1 s freshness."""
        return self.localisation.pose(self.now())

    def progress(self, t):
        """How far along its path is the robot? Searched only ahead and inside this section. No position, or too far off: everybody has to stop."""
        b, m = self.bot, self.bot.m; p = self.locate()
        if p:
            self.pose, self.seen = p, t
        elif t-self.seen > 2:
            return b.fail('lost its position (no fresh localisation for 2 s)', everybody=True)
        if self.eye and self.eye.job:                                                               # no search along the path: the supervisor chooses its own, and may back up
            self.turned = self.pose[2]
            if why := self.eye.watch(t, self.pose):
                b.fail(why, everybody=True); self.halt = math.inf      # from now on nothing but stop orders on its wheels; brake() inside fail() would only stop it for a moment
            return
        if not m or not m.busy or b.state == 'FAULT':
            self.turned = self.pose[2]; return
        q = m.r.xy[m.i:min(m.r.sec[m.sec][1], m.i+24)+1]; d = np.hypot(q[:, 0]-self.pose[0], q[:, 1]-self.pose[1]); m.i += int(d.argmin())
        if d.min() > .5:
            return b.fail(f'left its path by {d.min():.2f} m', everybody=True)
        m.off = max(m.off, float(d.min())) if b.state == 'CHECK' else 0.0
        if abs((self.pose[2]-self.turned+math.pi) % (2*math.pi)-math.pi) > .05:                     # turning on the spot is progress too
            self.turned = self.pose[2]; m.moved = (t, m.moved[1])

    def pause(self, s):
        end = time.monotonic()+s
        while (left := end-time.monotonic()) > 0:
            serve(self.ex, min(left, .015))

    def ready(self, limit=100):
        """Wait until this robot's Nav2 is active and it knows where it is. If the start-up lost a reply, it is asked for again every 15 s."""
        t0 = time.monotonic(); again = t0+15; ask, make = self.create_client(Trigger, f'/{self.k}/lifecycle_manager/is_active'), self.create_client(ManageLifecycleNodes, f'/{self.k}/lifecycle_manager/manage_nodes'); order = ManageLifecycleNodes.Request
        while time.monotonic() < t0+limit:
            if ask.service_is_ready():
                ask.call_async(Trigger.Request()).add_done_callback(lambda f: f.result().success and setattr(self, 'up', True))
            if self.up and self.client.server_is_ready() and self.locate() and (not self.eye or self.eye.client.server_is_ready()):
                return True
            if time.monotonic() > again and not self.up:
                again += 15; print(self.k, 'asks for the Nav2 start-up again', flush=True); make.call_async(order(command=order.RESET)).add_done_callback(lambda f: make.call_async(order(command=order.STARTUP)))
            self.pause(.5)
        return False

    def run(self):
        if not self.ready():
            print(self.k, 'start-up incomplete', flush=True); return 1
        self.pose, self.seen = self.locate(), self.now(); print(f'{self.k} ready, {self.bot.law}, battery {self.bot.pct:.0f} %', flush=True); slow = 0.0
        while True:
            t = self.now(); tick = time.monotonic(); at = lambda what: self.started and what in self.trouble and t-self.started > self.trouble[what]
            aroused(self.trouble, self.bot, t-self.started) if self.started else None
            if at('dies_at_s'):                                                                     # test: the program crashes on the way
                os._exit(9)
            if at('lost_at_s') and self.bot.state != 'FAULT':                                       # test: as if the localisation had gone
                self.bot.fail('lost its position (made-up test fault)', everybody=True)
            if self.started:
                self.progress(t); self.bot.pose = self.pose; self.bot.tick(t)
            for due, m in [h for h in self.held if h[0] <= t]:
                self.held.remove((due, m)); self.out.publish(String(data=json.dumps(m)))
            if time.monotonic() < self.halt or self.bot.m and self.bot.m.hand:                      # stands still for as long as its fork is at work
                self.stop.publish(Twist())
            else:
                self.resume_drive()
            x, y, w = self.pose; self.drive_lease.publish(Header(stamp=rclpy.time.Time(nanoseconds=int(t*1e9)).to_msg(), frame_id=self.k)); self.send({**self.bot.report_state(), 't': round(t, 2), 'pose': [round(x, 3), round(y, 3), round(w, 3)]}); busy = time.monotonic()-tick
            if busy > slow+.02:
                slow = busy; print(f'{self.k} slowest step so far {1e3*busy:.0f} ms', flush=True)
            self.pause(max(.005, .1-busy))


if __name__ == '__main__':
    out, k = sys.argv[1:3]; c = json.load(open(out+'/scenario.json')); signal.signal(signal.SIGINT, lambda *_: os._exit(0)); rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    code = Body(k, c['battery'][k], c['trouble'].get(k, {}), out, sorted(c['battery']), c.get('site'), bool(c.get('dock')), bool(c.get('loads'))).run(); os._exit(code)
