#!/usr/bin/env python3
"""Orderly Nav2 lifecycle shutdown while component executors are still live.
Normal headless mission end only (sealed score (PASS or FAIL unchanged) + paused owned world). Sealed terminal FAULT only if all actual robot bodies are independently stopped for the final second; original FAIL stays FAIL. No lifecycle change in GUI or Ctrl-C. No new driving command.
"""
import csv,json,math,os,pathlib,re,sys,time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.srv import ManageLifecycleNodes
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
ROOT=pathlib.Path(__file__).resolve().parents[1]

def check_scope(run):
 run=run.resolve();assert run.is_relative_to(ROOT/'results') and (run/'run.world').is_file(),run
 assert os.environ.get('FLEET')==str(ROOT) and os.environ.get('ROS_DOMAIN_ID')=='92' and os.environ.get('ROS_LOCALHOST_ONLY')=='1' and os.environ.get('GAZEBO_MASTER_URI')=='http://127.0.0.1:11492'
 matches=[]
 for p in pathlib.Path('/proc').glob('[0-9]*/cmdline'):
  try:
   args=p.read_bytes().split(b'\0');scope=(p.parent/'environ').read_bytes().split(b'\0')
   if p.parent.stat().st_uid==os.getuid() and args and pathlib.Path(os.fsdecode(args[0])).name=='gzserver' and os.fsencode(run/'run.world') in args and os.fsencode('FLEET='+str(ROOT)) in scope:matches.append(int(p.parent.name))
  except (OSError,ValueError):pass
 assert len(matches)==1,('expected one owned paused world',matches)
 pause=(run/'shutdown_pause.log').read_text();assert ('owned_gzserver '+str(matches[0])) in pause and 'PAUSE_CONFIRMED' in pause and 'paused: true' in pause and 'paused: false' not in pause
 return matches[0]

def expected(run):
 out={}
 for f in sorted(run.glob('R[0-9][0-9].yaml')):
  k=f.stem;assert re.fullmatch(r'R\d\d',k);prefix='/'+k;z=yaml.safe_load(f.read_text());d=z[prefix+'/lifecycle_manager']['ros__parameters']['node_names'];assert d and len(set(d))==len(d) and set(d)<={'amcl','controller_server','velocity_smoother'} and 'amcl' in d
  out[prefix+'/lifecycle_manager']=[prefix+'/'+x for x in d]
 assert out
 z=yaml.safe_load((ROOT/'config/shared.yaml').read_text());d=z['/lifecycle_manager_map']['ros__parameters']['node_names'];assert d==['map_server'];out['/lifecycle_manager_map']=['/map_server'];return out

def seal(run):
 run=pathlib.Path(run);q=json.loads((run/'result.json').read_text());assert q['result'] in ('PASS','FAIL') and q['safety'] in ('PASS','FAIL');ev=[json.loads(l) for l in (run/'events.jsonl').read_text().splitlines() if l.strip()];end=[e for e in ev if e['event']=='END'];assert len(end)==1
 if end[0]['result']=='ALL HOME':return {'status':'PASS','terminal':'ALL HOME','score':q['result']}
 assert end[0]['result']=='FAULT' and q['result']==q['safety']=='FAIL';t=float(end[0]['t']);expected=set(json.loads((run/'scenario.json').read_text())['battery']);rows={k:[] for k in expected}
 # Only the sealed referee truth file after terminal END and score. Never read by the motion controller.
 for z in csv.DictReader((run/'truth.csv').open()):
  stamp=float(z['t']);k=z['robot']
  if t-1.08<=stamp<=t+.1:
   assert k in rows;v=tuple(float(z[a]) for a in ('t','x','y','yaw','speed'));assert all(math.isfinite(a) for a in v);rows[k].append(v)
 proof={}
 for k,a in rows.items():
  assert len(a)>=20 and a[0][0]<=t-1.0 and a[-1][0]>=t-.1 and all(0<b[0]-x[0]<=.10 for x,b in zip(a,a[1:]));speed=max(abs(x[4]) for x in a);travel=max(math.hypot(x[1]-a[0][1],x[2]-a[0][2]) for x in a);yaw=max(abs(math.remainder(x[3]-a[0][3],2*math.pi)) for x in a);assert speed<=.02 and travel<=.02 and yaw<=.03;proof[k]={'samples':len(a),'first':a[0][0],'last':a[-1][0],'max_speed_mps':speed,'max_travel_m':travel,'max_yaw_change_rad':yaw}
 return {'status':'PASS','terminal':'FAULT','score':'FAIL','safety':'FAIL','actual_stopped_all_robots':proof,'failed_mission_unchanged':True}

def query_states(node,clients,deadline,t0,trace,phase):
 """Retry only idempotent read requests whose actual responses are absent.
 All attempts share the original absolute whole-shutdown deadline. Keep older
 outstanding reads eligible (late replies may be valid); no write or lifecycle
 transition is retried and no response is inferred from service discovery."""
 pending={k:[] for k in clients};sent={k:0 for k in clients};due={k:t0 for k in clients};out={}
 phase_trace=trace.setdefault(phase,{k:[] for k in clients})
 def log(k,event,**v):phase_trace[k].append(dict(event=event,elapsed_s=round(time.monotonic()-t0,6),**v))
 def release(k,f):
  if not f.done():
   try:clients[k].remove_pending_request(f)
   except KeyError:pass
   f.cancel()
 try:
  while len(out)<len(clients):
   now=time.monotonic()
   if now>=deadline:raise RuntimeError('lifecycle state read deadline: '+str(sorted(set(clients)-set(out))))
   for k,c in clients.items():
    if k in out:continue
    for attempt,f in list(pending[k]):
     if not f.done():continue
     pending[k].remove((attempt,f))
     try:
      x=f.result();state={'id':int(x.current_state.id),'label':str(x.current_state.label)}
     except Exception as e:log(k,'read_exception',attempt=attempt,error=repr(e));continue
     # Do not mask a real wrong state with later attempts. Caller must assert exact ACTIVE/FINALIZED.
     out[k]=state;log(k,'actual_response',attempt=attempt,state=state)
     for _,other in pending[k]:release(k,other)
     pending[k].clear();break
    if k in out:continue
    now=time.monotonic()
    if now>=deadline:break
    if c.service_is_ready() and sent[k]<4 and now>=due[k]:
     sent[k]+=1;attempt=sent[k];due[k]=now+(0.5,1.0,1.5,8.0)[attempt-1]
     try:
      f=c.call_async(GetState.Request());pending[k].append((attempt,f));log(k,'request_sent',attempt=attempt)
     except Exception as e:log(k,'send_exception',attempt=attempt,error=repr(e))
   if len(out)==len(clients):
    if time.monotonic()>deadline:raise RuntimeError('lifecycle state read completed after deadline')
    return out
   rclpy.spin_once(node,timeout_sec=max(0.,min(.025,deadline-time.monotonic())))
 finally:
  for k,fs in pending.items():
   for _,f in fs:release(k,f)

def quiesce(run):
 run=pathlib.Path(run).resolve();pid=check_scope(run);targets=expected(run);t0=time.monotonic();deadline=t0+8.;r=dict(status='FAIL',owned_gzserver=pid,targets=targets,verified_initial={},manager_responses={},verified_final={},wall_budget_s=8,reason=None,state_read_attempts={})
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Node('fleet_orderly_end',enable_rosout=False,start_parameter_services=False)
 try:
  managers={m:node.create_client(ManageLifecycleNodes,m+'/manage_nodes') for m in targets};states={n:node.create_client(GetState,n+'/get_state') for nodes in targets.values() for n in nodes}
  def wait_ready(cs):
   while not all(c.service_is_ready() for c in cs.values()):
    if time.monotonic()>=deadline:raise RuntimeError('missing expected lifecycle services: '+str([k for k,c in cs.items() if not c.service_is_ready()]))
    rclpy.spin_once(node,timeout_sec=.02)
  def call(cs,request,parse):
   wait_ready(cs);futures={k:c.call_async(request()) for k,c in cs.items()}
   while not all(f.done() for f in futures.values()):
    if time.monotonic()>=deadline:raise RuntimeError('lifecycle response deadline: '+str([k for k,f in futures.items() if not f.done()]))
    rclpy.spin_once(node,timeout_sec=.025)
   return {k:parse(f.result()) for k,f in futures.items()}
  wait_ready(managers);r['verified_initial']=query_states(node,states,deadline,t0,r['state_read_attempts'],'initial');assert all(v['id']==State.PRIMARY_STATE_ACTIVE for v in r['verified_initial'].values()),r['verified_initial']
  # Shutdown each robot's lifecycle manager in parallel while its AMCL executor still responds; map last.
  for group in ({m:c for m,c in managers.items() if m!='/lifecycle_manager_map'},{'/lifecycle_manager_map':managers['/lifecycle_manager_map']}):
   response=call(group,lambda:ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN),lambda x:x.success is True);r['manager_responses'].update(response);assert all(response.values()),response
   observed=query_states(node,{n:states[n] for m in group for n in targets[m]},deadline,t0,r['state_read_attempts'],'final_robots' if '/lifecycle_manager_map' not in group else 'final_map');r['verified_final'].update(observed);assert all(v['id']==State.PRIMARY_STATE_FINALIZED for v in observed.values()),observed
  assert set(r['manager_responses'])==set(targets) and set(r['verified_initial'])==set(r['verified_final'])==set(states);r['status']='PASS'
 except BaseException as e:r['reason']=repr(e);raise
 finally:
  r['wall_s']=round(time.monotonic()-t0,3);print(json.dumps(r),flush=True);node.destroy_node();rclpy.shutdown()
 return r

if __name__=='__main__':
 if len(sys.argv)==3 and sys.argv[1]=='--seal-only':print(json.dumps(seal(pathlib.Path(sys.argv[2]))),flush=True)
 else:
  run=pathlib.Path(sys.argv[1]);seal(run);quiesce(run)
