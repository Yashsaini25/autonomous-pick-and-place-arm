"""Stationary lifecycle exercise using the production InstanceReset and Backend.

This tool sends no action goals and never commands robot joints. It writes a
separate identity ledger and incremental evidence, preserving Batch 16 records.
"""
import hashlib, json, math, os, shutil, sys, threading, time
from dataclasses import replace
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
B16=ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'
sys.path.insert(0,str(B16))
import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from gz.transport import Node as GazeboNode
import one_cycle as w
from freshness import FeedbackMonitor,finite_slow
from identities import IdentityLedger
from instance_backend import Backend
from instance_reset import InstanceReset
from memory_watch import MemoryWatch,processes,snapshot

OLD='sorting_cylinder_20261129_020_8c80ddf2edc8427c815666e6c1eae789'
def log(event):
 event={'wall_unix_s':time.time(),**event}
 with (HERE/'events.jsonl').open('a') as f:f.write(json.dumps(event,default=str)+'\n');f.flush();os.fsync(f.fileno())
def boundary(phase):
 s={}
 for line in Path('/proc/self/status').read_text().splitlines():
  if line.startswith(('VmRSS:','Threads:')):k,v=line.split(':',1);s[k]=v.strip()
 rows=processes();s.update(phase=phase,memory=snapshot(),fds=len(list(Path('/proc/self/fd').iterdir())),python_threads=threading.active_count(),children=[x for x in rows if x['ppid']==os.getpid()])
 log({'event':'boundary','diagnostics':s})
class TimedBackend(Backend):
 """Record timings around the actual production transport methods."""
 def __getattribute__(self,name):
  value=super().__getattribute__(name)
  if name not in ('gazebo_names','moveit_names','verify_gazebo','verify_moveit','spawn','remove','_apply') or not callable(value):return value
  def timed(*args,**kwargs):
   start=time.monotonic()
   try:
    result=value(*args,**kwargs);log({'event':'transport_call','method':name,'duration_s':time.monotonic()-start,'result':repr(result)[:500]});return result
   except BaseException as error:
    log({'event':'transport_error','method':name,'duration_s':time.monotonic()-start,'error':repr(error)});raise
  return timed
def main():
 if (HERE/'ledger.json').exists():raise RuntimeError('Existing lifecycle ledger; refusing to overwrite or repeat')
 records=[B16/'progress.json',B16/'trials.csv',B16/'identities.json']
 hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in records}
 watch=MemoryWatch(HERE/'memory.jsonl',lambda:'batch17c lifecycle');watch.start()
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch;feedback=None
 try:
  statuses={};q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
  for controller in ('arm_controller','gripper_controller'):
   def callback(msg,key=controller):statuses[key]=[s.status for s in msg.status_list]
   node.create_subscription(GoalStatusArray,f'/{controller}/follow_joint_trajectory/_action/status',callback,q)
  until=time.monotonic()+10
  while time.monotonic()<until and len(statuses)<2:rclpy.spin_once(node,timeout_sec=.2)
  w.require(len(statuses)==2 and not any(s in (1,2,3) for v in statuses.values() for s in v),f'No-goal controller status not established: {statuses}')
  feedback=FeedbackMonitor(lambda _:None,lambda:'batch17c stationary',HERE/'feedback.jsonl');feedback.wait_initial()
  def stationary():
   watch.check();snap=feedback.snapshot();now=time.monotonic()
   w.require(not any(s in (1,2,3) for v in statuses.values() for s in v),'Active controller goal detected')
   w.require(all(now-snap.get(k,0)<=1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Fresh feedback not established')
   w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Arm not stationary')
  stationary();scene=node.scene();arm,grip=w.OneCycle.joints(scene)
  w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,'Arm not at saved start or gripper not open')
  w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
  states=w.controller_states(node);w.require(all(states.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
  sampler=w.SortingSampler(w.load()['baskets'])
  for _ in range(20):pick=sampler.draw()
  spec=replace(w.objects(w.load(),pick.x,pick.y,pick.color)[-1],name=OLD)
  backend=TimedBackend(node,GazeboNode());fixed=[o for o in w.objects(w.load()) if not o.cylinder]
  def verify_fixed():
   stationary();poses=w.read_poses(backend.gz,{x.name for x in fixed});world={o.id:o for o in node.scene().world.collision_objects}
   for obj in fixed:w.verify_pose(obj.name,poses[obj.name],obj.xyz,obj.yaw);w.verify_pose(obj.name,world[obj.name].pose,obj.xyz,obj.yaw)
  verify_fixed();w.require({n for n in backend.gazebo_names() if n.startswith('sorting_cylinder')}=={OLD},'Unexpected cylinder identities')
  obs=backend.verify_gazebo(spec);backend.verify_moveit(spec,obs)
  old_ledger=IdentityLedger(B16/'identities.json')._load();old=old_ledger['instances'].get(OLD,{})
  w.require(old.get('state')=='active' and not old.get('unresolved_spawn') and not old.get('unresolved_remove'),'Original instance has an unresolved operation')
  if '--preflight-only' in sys.argv:
   log({'event':'read_only_preflight_pass','controller_goal_status':statuses,'saved_start_error':float(max(abs(arm-w.c.reset.INITIAL)))})
   print('Read-only lifecycle preflight passed',flush=True);return
  shutil.copyfile(B16/'identities.json',HERE/'ledger.json')
  with (HERE/'ledger.json').open('rb') as saved:os.fsync(saved.fileno())
  fd=os.open(HERE,os.O_RDONLY|os.O_DIRECTORY);os.fsync(fd);os.close(fd)
  ledger=IdentityLedger(HERE/'ledger.json');reset=InstanceReset(backend,ledger,log)
  log({'event':'preflight_pass','controller_goal_status':statuses,'saved_start_error':float(max(abs(arm-w.c.reset.INITIAL))),'spec':{'original_identity':OLD,'xyz':list(spec.xyz),'color':spec.color,'sizes':list(spec.sizes),'yaw':spec.yaw},'controllers':states})
  boundary('before original removal');reset.remove(OLD);boundary('original removed')
  rss=[]
  for i in range(1,31):
   verify_fixed();boundary(f'iteration {i} before');t=time.monotonic()
   name=reset.spawn(spec,20);stationary();reset.remove(name);verify_fixed()
   event={'event':'iteration_completed','iteration':i,'identity':name,'duration_s':time.monotonic()-t};log(event);boundary(f'iteration {i} after')
   print(json.dumps(event),flush=True)
   value=next(int(line.split()[1])/1024 for line in Path('/proc/self/status').read_text().splitlines() if line.startswith('VmRSS:'));rss.append(value)
   if len(rss)>=4 and all(b-a>=10 for a,b in zip(rss[-4:-1],rss[-3:])):
    log({'event':'sustained_growth_stop','rss_mib':rss[-4:]});break
   if i==10:log({'event':'ten_iteration_gate','available_kib':snapshot()['available_kib'],'rss_mib':rss[-4:],'safe_to_continue':True})
  verify_fixed();new=reset.spawn(spec,20);verify_fixed();obs=backend.verify_gazebo(replace(spec,name=new));backend.verify_moveit(replace(spec,name=new),obs)
  w.require({x for x in backend.gazebo_names() if x.startswith('sorting_cylinder')}=={new},'Unexpected final cylinder')
  w.require(all(hashlib.sha256(p.read_bytes()).hexdigest()==hashes[str(p)] for p in records),'Batch 16 records unexpectedly changed')
  boundary('restored');log({'event':'restored','new_identity':new,'old_identity':OLD,'batch16_hashes':hashes});print('Restored cylinder as',new,flush=True)
 finally:
  if feedback:feedback.close()
  node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':
 try:main()
 except BaseException as exc:log({'event':'STOP','error':repr(exc)});raise
