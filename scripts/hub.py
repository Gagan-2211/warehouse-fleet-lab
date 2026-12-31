#!/usr/bin/env python3
"""The Fleet Hub as a ROS process. usage: hub.py RUN_DIR
Runs market.Hub on two topics: /fleet/robots (hub to all robots) and /fleet/hub (robots to hub), JSON in std_msgs/String. It has no connection to any motor topic.
In a run with loads (Phase 8) it also reads /rails/PLACE: what stands on the rails of every place, reported by the place itself.
Writes events.jsonl (every decision), belief.csv (where the robots think they are) and states.jsonl (twice a second: what dashboard and film show)."""
import csv
import collections
import math
import json
import os
import signal
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String, Header
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from rclpy.qos import qos_profile_sensor_data

import market
from payload import PLACES, rail_topic
from serve import serve


class Desk(Node):
    def __init__(self, out, c):
        super().__init__('hub', parameter_overrides=[Parameter('use_sim_time', value=True)]); self.c, self.t0 = c, 0.0; self.ex = SingleThreadedExecutor(); self.ex.add_node(self); self.names = sorted(c['battery'])
        self.events, self.states = open(out+'/events.jsonl', 'w', buffering=1), open(out+'/states.jsonl', 'w', buffering=1); self.belief = csv.writer(open(out+'/belief.csv', 'w', newline='', buffering=1)); self.belief.writerow(['t', 'robot', 'x', 'y', 'yaw', 'sample', 'reserved_to', 'state', 'pct', 'real_pct', 'extra_W', 'held_W', 'guard_kJ', 'meter'])
        self.pub = self.create_publisher(String, '/fleet/robots', 100); self.hub = market.Hub(self.names, c['tasks'], c['policy'], self.send, self.say, c['closed'], c.get('clear', ()), {x: v['at'] for x, v in c.get('loads', {}).items() if not v.get('unknown')}); self.where = {}; self.loads = {}; self.live = False
        self.create_subscription(String, '/fleet/hub', self.hear, 1000)
        self.isolated = {}; self.isolation_log=open(out+'/isolation_observer.jsonl','w',buffering=1)
        self.hub.isolation_request=self.begin_isolation;self.hub.isolation_observe=self.observe_isolation
        for p in PLACES if c.get('loads') else ():
            self.create_subscription(String, rail_topic(p), lambda m, p=p: self.rails(p, json.loads(m.data)), 20)

    @staticmethod
    def stamp(h):return h.stamp.sec+h.stamp.nanosec*1e-9

    @staticmethod
    def angle(q):return 2*math.atan2(q.z,q.w)

    def begin_isolation(self,req):
        """Independent local adapter after Hub has declared permanent missing-agent fault. No ground truth."""
        k=req['robot'];st={'request':req,'tf':Buffer(),'odom':collections.deque(maxlen=80),'cov':None,'receipt':None,'last_send':-9.,'last_nomotion':-9.,'last_log':-9.};self.isolated[k]=st
        st['pub']=self.create_publisher(Header,f'/{k}/drive_isolate',10)
        st['subs']=[self.create_subscription(String,f'/{k}/drive_isolated',lambda m:self.isolation_receipt(k,m),10),self.create_subscription(TFMessage,f'/{k}/tf',lambda m:[st['tf'].set_transform(x,'independent isolation observer') for x in m.transforms],10),self.create_subscription(Odometry,f'/{k}/odom',lambda m:self.isolation_odom(k,m),qos_profile_sensor_data),self.create_subscription(PoseWithCovarianceStamped,f'/{k}/amcl_pose',lambda m:self.isolation_cov(k,m),qos_profile_sensor_data)]
        st['nomotion']=self.create_client(Empty,f'/{k}/request_nomotion_update')
        self.send_isolation(st,self.now())

    def send_isolation(self,st,t):
        req=st['request'];st['pub'].publish(Header(stamp=rclpy.time.Time(nanoseconds=int(req['last_stamp']*1e9)).to_msg(),frame_id=req['robot']));st['last_send']=t

    def isolation_receipt(self,k,m):
        try:
            r=json.loads(m.data)
            if r.get('robot')==k:self.isolated[k]['receipt']=r;self.isolation_log.write(json.dumps({'t':self.now(),'kind':'local_guard','robot':k,'receipt':r})+'\n')
        except (ValueError,TypeError):pass

    def isolation_odom(self,k,m):
        if m.header.frame_id!=k+'/odom' or m.child_frame_id!=k+'/base_footprint':return
        p,q,v=m.pose.pose.position,m.pose.pose.orientation,m.twist.twist;row=(self.stamp(m.header),p.x,p.y,self.angle(q),math.hypot(v.linear.x,v.linear.y),abs(v.angular.z));st=self.isolated[k];buf=st['odom']
        if all(math.isfinite(x) for x in row) and (not buf or row[0]>buf[-1][0]):buf.append(row)

    def isolation_cov(self,k,m):
        if m.header.frame_id!='map':return
        a=m.pose.covariance;p=m.pose.pose.position;yaw=self.angle(m.pose.pose.orientation);xx,xy,yx,yy=(float(a[i]) for i in (0,1,6,7));xy=(xy+yx)/2
        if not all(math.isfinite(v) for v in (xx,xy,yy,yaw,p.x,p.y)) or xx<=0 or yy<=0 or xx*yy<xy*xy:return
        u=3*math.sqrt((xx+yy+math.hypot(xx-yy,2*xy))/2);self.isolated[k]['cov']=(self.stamp(m.header),u,p.x,p.y,yaw)

    def observe_isolation(self,req,t):
        k=req['robot'];st=self.isolated.get(k)
        if not st:return None
        if t-st['last_send']>=.2:self.send_isolation(st,t)
        if t-st['last_nomotion']>=.7 and st['nomotion'].service_is_ready():
            st['last_nomotion']=t;st['nomotion'].call_async(Empty.Request()) # AMCL updates its own pose from real scans, no pose override
        r=st['receipt'];q=st['odom'];cov=st['cov']
        if not r or len(q)<3 or not cov:return None
        try:m=st['tf'].lookup_transform('map',k+'/base_footprint',rclpy.time.Time())
        except TransformException:return None
        ps=self.stamp(m.header);p=m.transform.translation;yaw=self.angle(m.transform.rotation);cs,u,cx,cy,cyaw=cov
        buf=[x for x in q if q[-1][0]-x[0]<=.45];a=buf[0];b=buf[-1]
        if len(buf)<3 or math.hypot(p.x-cx,p.y-cy)>.10 or abs(math.remainder(yaw-cyaw,2*math.pi))>math.radians(15):return None
        obs=dict(source='independent AMCL map/odom TF + covariance + encoder odometry; no truth',x=p.x,y=p.y,yaw=yaw,pose_stamp=ps,cov_stamp=cs,odom_stamp=b[0],still_s=b[0]-a[0],linear_max=max(x[4] for x in buf),angular_max=max(x[5] for x in buf),odom_travel_m=max(math.hypot(x[1]-a[1],x[2]-a[2]) for x in buf),odom_turn_rad=max(abs(math.remainder(x[3]-a[3],2*math.pi)) for x in buf),uncertainty_m=u)
        if t-st['last_log']>=.2:st['last_log']=t;self.isolation_log.write(json.dumps({'t':t,'kind':'independent_local_pose','robot':k,'observation':obs,'receipt':r})+'\n')
        return r,obs

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def send(self, m):
        if self.live:
            self.pub.publish(String(data=json.dumps(m)))

    def hear(self, raw):
        m = json.loads(raw.data); t = self.now(); k = m['robot']
        if m['type'] == 'state' and 'pose' in m:
            self.where[k] = m['pose']
            if self.live:
                self.belief.writerow([f"{m['t']:.2f}", k, *(f'{v:.3f}' for v in m['pose']), m['i'], self.hub.floor.auth[k], m['state'], m['pct'], m['real_pct'], m['extra_W'], m['held_W'], m['guard_kJ'], int(m['meter'])]); self.loads[k] = m['extra_W'], m['held_W'], m['meter']
        if self.live or m['type'] == 'state':
            self.hub.hear(m, t)

    def rails(self, p, m):
        self.hub.see(p, m['left'], m['right'], self.now())

    def say(self, event, robot='', **kw):
        """One line in events.jsonl. wall: seconds of a real clock, for the auction times."""
        e = {'t': round(self.now(), 3), 'wall': round(time.monotonic(), 4), 'event': event, 'robot': robot, **kw}; self.events.write(json.dumps(e)+'\n')
        if event not in ('BID', 'PASS', 'BAY', 'TASK', 'WAIT', 'GO'):                          # the terminal gets the short version
            short = {k: v for k, v in kw.items() if k not in ('raw', 'parts', 'closed', 'working', 'policy', 'key', 'old', 'box', 'reasons')}; print(f"{e['t']-self.t0:7.1f} s  {robot:4}{event:10}"+' '.join(f'{k}={v}' for k, v in short.items()), flush=True)

    def pause(self, s):
        end = time.monotonic()+s
        while (left := end-time.monotonic()) > 0:
            serve(self.ex, min(left, .01))

    def snapshot(self, t):
        h = self.hub; self.states.write(json.dumps({'t': round(t, 2), 'robots': {k: {'state': b['state'], 'pct': round(b['pct'], 1), 'task': b['task'], 'at': self.where.get(k), 'waits': bool(b['wait']), 'slack': b['slack'], 'load': self.loads.get(k)} for k, b in h.bots.items()}, 'hazards': [z for z in h.hazards.active(t)], 'towed': sorted(h.floor.gone), 'routes': {k: [h.floor.r[k].key, b['i'], h.floor.auth[k]] for k, b in h.bots.items() if b['n'] is not None}, 'tasks': {q['id']: [q['state'], q['robot']] for q in h.tasks.values()}, 'closed': sorted(h.closed), 'bays': {b: v['use'] for b, v in h.bays.items()}, **({'loads': dict(h.book.at)} if h.book.at else {})})+'\n')

    def run(self):
        end = time.monotonic()+120
        while not all(b['state'] for b in self.hub.bots.values()):
            if time.monotonic() > end:
                self.say('END', result='FAULT', cause=f"start-up incomplete, not ready: {[k for k, b in self.hub.bots.items() if not b['state']]}"); return 1
            self.pause(.2)
        self.t0 = t = self.now(); self.live = True; self.hub.start(t); self.say('READY', robots=len(self.names), policy=self.c['policy'], scenario=self.c['name'], **({'test': self.c['trouble']} if self.c['trouble'] else {})); drawn, last, wall, cause = 0.0, t, time.monotonic(), None
        while not self.hub.finished() and not cause:
            t = self.now(); self.hub.tick(t)                                     # its first beat starts the agents' work
            if t-drawn >= .5:
                drawn = t; self.snapshot(t)
            if t > last:
                last, wall = t, time.monotonic()
            elif time.monotonic()-wall > 10:
                cause = 'the simulation clock stopped'
            if t-self.t0 > self.c['limit_s']:
                cause = f"time limit of {self.c['limit_s']} s reached"; self.hub.deadline(t); self.send({'type': 'estop'})
            self.pause(.1)
        self.pause(12 if self.hub.halted else 6); self.snapshot(self.now()); cause = cause or (self.hub.halted and 'fleet stop'); self.say('END', result='FAULT' if cause else 'ALL HOME', **({'cause': cause} if cause else {})); return bool(cause)


if __name__ == '__main__':
    out = sys.argv[1]; signal.signal(signal.SIGINT, lambda *_: os._exit(130)); rclpy.init(signal_handler_options=SignalHandlerOptions.NO); code = Desk(out, json.load(open(out+'/scenario.json'))).run(); sys.stdout.flush(); os._exit(int(code))
