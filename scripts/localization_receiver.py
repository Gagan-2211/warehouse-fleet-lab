#!/usr/bin/env python3
"""Dedicated local TF receive path. No truth, pose override, synthetic fallback, or timeout extension.
The market/action executor cannot starve this subscriber. Latest dynamic transform data is bounded
and best-effort, as the independent healthy native observer; tf2 performs the same map->base lookup.
"""
import json,math,pathlib,threading,time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor,ExternalShutdownException
from rclpy.qos import QoSProfile,QoSReliabilityPolicy,QoSHistoryPolicy,QoSDurabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer,TransformException

MAX_SOURCE_AGE_S=1.0

class LocalizationReceiver:
    def __init__(self,k,out):
        self.k=k;self.lock=threading.Lock();self.buffer=Buffer();self.error=None;self.last_now=None;self.last_report=-math.inf;self.last_status=None;self.closed=False
        self.edges={('map',k+'/odom'):None,(k+'/odom',k+'/base_footprint'):None};self.counts={key:0 for key in self.edges};self.dropped={key:0 for key in self.edges};self.rejects=0
        self.log=open(pathlib.Path(out)/f'localisation_rx_{k}.jsonl','x',buffering=1)
        self.node=Node('localisation_rx',namespace='/'+k,enable_rosout=False,start_parameter_services=False)
        qos=QoSProfile(depth=30,history=QoSHistoryPolicy.KEEP_LAST,reliability=QoSReliabilityPolicy.BEST_EFFORT,durability=QoSDurabilityPolicy.VOLATILE)
        self.sub=self.node.create_subscription(TFMessage,f'/{k}/tf',self.receive,qos);self.executor=SingleThreadedExecutor(context=self.node.context);self.executor.add_node(self.node);self.thread=threading.Thread(target=self.spin,name=f'{k}-localisation-rx',daemon=True);self.thread.start()
    @staticmethod
    def stamp(header):return header.stamp.sec+header.stamp.nanosec*1e-9
    def spin(self):
        try:
            while not self.closed and rclpy.ok(context=self.node.context):self.executor.spin_once(timeout_sec=.05)
        except ExternalShutdownException:pass
        except BaseException as e:
            with self.lock:self.error=repr(e)
    def receive(self,m):
        # Only the two native dynamic edges this robot actually needs; no tf_static/truth/or unrelated frame.
        with self.lock:
            for x in m.transforms:
                key=(x.header.frame_id,x.child_frame_id)
                if key not in self.edges:continue
                st=self.stamp(x.header);v=x.transform.translation;q=x.transform.rotation;values=(st,v.x,v.y,v.z,q.x,q.y,q.z,q.w)
                if not all(math.isfinite(z) for z in values) or st<0 or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.001:
                    self.rejects+=1;continue
                old=self.edges[key]
                if old and st<=old[0]:self.dropped[key]+=1;continue
                try:self.buffer.set_transform(x,'localisation_rx')
                except Exception:self.rejects+=1;continue
                self.edges[key]=(st,time.monotonic());self.counts[key]+=1
    def pose(self,now):
        """Same latest common-time tf2 transform; original strict <1s source age. No cached pose returned on failure."""
        with self.lock:
            if self.last_now is not None and now<self.last_now-1e-6:self.error='simulation clock moved backwards'
            self.last_now=now;reason=None;result=None;stamp=None;age=None
            if self.error:reason='receiver error: '+self.error
            elif not all(self.edges.values()):reason='missing native map or odom transform'
            else:
                try:
                    x=self.buffer.lookup_transform('map',self.k+'/base_footprint',rclpy.time.Time());stamp=self.stamp(x.header);age=now-stamp;p=x.transform.translation;q=x.transform.rotation;vals=(p.x,p.y,2*math.atan2(q.z,q.w))
                    # Reject nonfinite or implausibly future composed data; never loosen the original upper bound.
                    if not all(math.isfinite(v) for v in (*vals,stamp,now,age)) or age<-.5:reason='invalid composed transform/time'
                    elif age>=MAX_SOURCE_AGE_S:reason='stale composed transform'
                    else:result=vals
                except TransformException as e:reason='tf2 lookup: '+str(e)
            status='FRESH' if result is not None else 'UNAVAILABLE'
            if status!=self.last_status or now-self.last_report>=1 or now<self.last_report:
                wall=time.monotonic();self.log.write(json.dumps({'t':now,'status':status,'reason':reason,'common_stamp':stamp,'age_s':age,'edges':{'map_odom' if key[0]=='map' else 'odom_base':{'stamp':v[0] if v else None,'receive_wall_age_s':wall-v[1] if v else None,'samples':self.counts[key],'old_rejected':self.dropped[key]} for key,v in self.edges.items()},'malformed_rejected':self.rejects},separators=(',',':'))+'\n');self.last_report=now;self.last_status=status
            return result
    def close(self):
        self.closed=True;self.executor.wake();self.thread.join(timeout=2);assert not self.thread.is_alive();self.executor.remove_node(self.node);self.node.destroy_node();self.executor.shutdown();self.log.close()
