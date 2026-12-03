"""Independent five-position pilot; one process per trial, no Batch 16 writes."""
import argparse,csv,gc,json,os,sys,time,threading
from dataclasses import replace
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
B16=ROOT/'experiments/cylinder_sorting/2026-12-01_batch16';sys.path.insert(0,str(B16))
import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from gz.transport import Node as GazeboNode
import one_cycle as w
import batch_runner as batch
from identities import IdentityLedger
from instance_backend import Backend
from instance_reset import InstanceReset
from freshness import FeedbackMonitor,finite_slow
from memory_watch import MemoryWatch,snapshot,processes
from scene_reconcile import wait_for

SEQUENCE=[8,14,16,13,19]
OLD='sorting_cylinder_20261129_020_fdf1e61427624ae0a46aad3c625be3c3'
STATE=HERE/'progress.json';LEDGER=HERE/'identities.json'
def samples():
 s=w.SortingSampler(w.load()['baskets']);all_=[s.draw() for _ in range(max(SEQUENCE))];return [all_[n-1] for n in SEQUENCE]
def atomic(p,data):
 temp=p.with_suffix(p.suffix+'.tmp')
 with temp.open('w') as f:json.dump(data,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
 os.replace(temp,p);fd=os.open(p.parent,os.O_RDONLY|os.O_DIRECTORY);os.fsync(fd);os.close(fd)
def log(data):
 data={'wall_unix_s':time.time(),**data}
 with (HERE/'events.jsonl').open('a') as f:f.write(json.dumps(data,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
def read_event(event):log({'event':'independent_readback',**event})
def read_names(method):return wait_for(lambda:sorted(method()),lambda value:True,record=read_event)
def verify_spec(backend,spec):
 observed=[]
 def read():
  observed[:]=[backend.verify_gazebo(spec)];return True
 wait_for(read,lambda value:value is True,record=read_event)
 def check():backend.verify_moveit(spec,observed[0]);return True
 wait_for(check,lambda value:value is True,record=read_event)
 return observed[0]
def preflight(node,backend,feedback,expected,allow_cancel_check=False):
 states={};q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE);subs=[]
 for key in ('arm_controller','gripper_controller'):
  def cb(msg,name=key):states[name]=[x.status for x in msg.status_list]
  subs.append(node.create_subscription(GoalStatusArray,f'/{key}/follow_joint_trajectory/_action/status',cb,q))
 t=time.monotonic()+10
 while len(states)<2 and time.monotonic()<t:rclpy.spin_once(node,timeout_sec=.2)
 for sub in subs:node.destroy_subscription(sub)
 if allow_cancel_check and len(states)<2:
  from action_msgs.srv import CancelGoal
  for key in ('arm_controller','gripper_controller'):
   if key not in states:
    response=node.call(CancelGoal,f'/{key}/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request(),timeout=4.)
    w.require(not response.goals_canceling and response.return_code in (0,2),'Unexpected active goal at restart boundary; hold')
    states[key]=[]
    log({'event':'empty_goal_check','controller':key,'return_code':response.return_code})
 w.require(len(states)==2 and not any(x in (1,2,3) for values in states.values() for x in values),f'Active or unverified controller goal: {states}')
 feedback.wait_initial();snap=feedback.snapshot();now=time.monotonic()
 w.require(all(now-snap.get(k,0)<=1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale feedback')
 w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Arm not stationary')
 scene=node.scene();arm,grip=w.OneCycle.joints(scene)
 w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,'Not at saved start with open gripper')
 w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
 controls=w.controller_states(node);w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Inactive controller')
 names=node.get_node_names()
 w.require(all(names.count(name)==1 for name in ('move_group','controller_manager','cylinder_sorting_preview','batch13_feedback_monitor')),'Missing or duplicate ROS nodes at boundary')
 fixed=[x for x in w.objects(w.load()) if not x.cylinder];poses=w.read_poses(backend.gz,{x.name for x in fixed});world={x.id:x for x in scene.world.collision_objects}
 for x in fixed:w.verify_pose(x.name,poses[x.name],x.xyz,x.yaw);w.verify_pose(x.name,world[x.name].pose,x.xyz,x.yaw)
 gz=read_names(backend.gazebo_names);mi=read_names(backend.moveit_names)
 want={expected} if expected else set()
 w.require({x for x in gz if x.startswith('sorting_cylinder')}==want,'Unexpected Gazebo cylinder')
 w.require({x for x in mi if x.startswith('sorting_cylinder')}==want,'Unexpected MoveIt cylinder')
 log({'event':'preflight','identity':expected,'goal_status':states,'saved_start_error_rad':float(max(abs(arm-w.c.reset.INITIAL))),'system':snapshot()})

def mk_spec(pick,identity):return replace(w.objects(w.load(),pick.x,pick.y,pick.color)[-1],name=identity)
class PilotCycle(w.OneCycle):
 def respawn_next(self):
  # Reuse the approved reset and collision-validation code while selecting the
  # next recorded pilot position instead of the next consecutive sampler draw.
  original=self.sample_index
  try:
   number=self.pilot_next_sample
   if number is None:self.sample_index=19;self.reset_to_same_sample=False
   else:self.sample_index=number-2;self.next_pick=self.pilot_next_pick;self.reset_to_same_sample=False
   start=time.monotonic();super().respawn_next();self.record.setdefault('planning_wall_s',{})['scene_reset']=time.monotonic()-start;self.save()
  finally:self.sample_index=original

def setup(node,backend,feedback):
 w.require(not STATE.exists() and not LEDGER.exists(),'Existing pilot state requires reconciliation')
 source=ROOT/'experiments/cylinder_sorting/2026-12-03_batch17c/ledger.json';old=IdentityLedger(source)._load()['instances'].get(OLD,{})
 w.require(old.get('state')=='active' and not old.get('unresolved_spawn') and not old.get('unresolved_remove'),'Old instance is unresolved')
 preflight(node,backend,feedback,OLD)
 # Recheck the seeded old cylinder before making any scene mutation.
 s=w.SortingSampler(w.load()['baskets'])
 for _ in range(20):old_pick=s.draw()
 old_spec=mk_spec(old_pick,OLD);verify_spec(backend,old_spec)
 ledger=IdentityLedger(LEDGER);ledger._write({'version':1,'instances':{'sorting_cylinder':{'state':'retired','unresolved_remove':True},OLD:dict(old)}})
 state={'version':1,'seed':20261129,'sequence':SEQUENCE,'selected':[{'sample':n,'color':p.color,'x':p.x,'y':p.y} for n,p in zip(SEQUENCE,samples())],'next_trial':1,'automatic_recoveries':0,'in_progress':'setup','stopped':None,'current_identity':OLD,'results':[]};atomic(STATE,state)
 reset=InstanceReset(backend,ledger,lambda e:log({'event':'scene_operation',**e}));reset.remove(OLD);identity=reset.spawn(mk_spec(samples()[0],OLD),SEQUENCE[0]);state.update(in_progress=None,current_identity=identity);atomic(STATE,state);preflight(node,backend,feedback,identity);log({'event':'setup_complete','identity':identity})

def trial(node,backend,feedback,watch,number):
 state=json.loads(STATE.read_text());w.require(not state.get('stopped') and not state.get('in_progress') and state['next_trial']==number,'Pilot progress is not a safe next trial')
 identity=state['current_identity'];preflight(node,backend,feedback,identity,allow_cancel_check=True)
 item=IdentityLedger(LEDGER)._load()['instances'].get(identity,{})
 w.require(item.get('state')=='active' and not item.get('unresolved_spawn') and not item.get('unresolved_remove'),'Current cylinder has an unresolved operation')
 index=SEQUENCE[number-1];spec=mk_spec(samples()[number-1],identity);verify_spec(backend,spec)
 feedback.close();feedback._pilot_closed=True
 state['in_progress']=number;atomic(STATE,state);started=time.monotonic();out=HERE/f'trial_{number:02}.json';cycle=None;outcome='ABORTED';reason=None;recovery=None;before=batch.boundary_diagnostics()
 try:
  cycle=PilotCycle(node,GazeboNode(),out,w.load(),index-1,cylinder_id=identity);cycle.pilot_next_sample=SEQUENCE[number] if number<len(SEQUENCE) else None;cycle.pilot_next_pick=samples()[number] if number<len(SEQUENCE) else None
  watch.phase=lambda:cycle.phase;cycle.record.update(pilot_trial=number,original_sample=index,cylinder_identity=identity,memory_before_mib=batch.available_mib(),runner_rss_before_mib=batch.runner_rss_mib(),actual_pick_xyz_m=w.xyz(cycle.models[identity]));cycle.run()
  if cycle.record.get('complete'):outcome='SUCCESS'
  elif cycle.record.get('failed_first_lift') and cycle.record.get('recovery_complete'):outcome='FAILED'
  else:raise RuntimeError('Cycle ended without a verified result')
 except BaseException as error:
  reason=str(error) or type(error).__name__;kind=batch.classify(error);outcome=kind or 'ABORTED'
  if cycle is not None:cycle.record['stop_reason']=reason;cycle.save()
  try:watch.check()
  except RuntimeError as memory_stop:
   reason+='; '+str(memory_stop);kind=None;outcome='ABORTED'
  if kind is not None and cycle is not None and state['automatic_recoveries']<2:
   state['automatic_recoveries']+=1;atomic(STATE,state)
   try:recovery=batch.recover(cycle)
   except BaseException as e:reason+='; recovery failed: '+str(e);kind=None
  if kind is None or recovery is None:state['stopped']=reason
 finally:
  if cycle is not None:
   cycle.record.update(wall_time_s=time.monotonic()-started,memory_after_mib=batch.available_mib(),runner_rss_after_mib=batch.runner_rss_mib());cycle.save();cycle.close()
  watch.phase=lambda:'pilot boundary'
 rec=cycle.record if cycle else {};drop=rec.get('drop',{});physical='SUCCESS' if drop.get('contained') is True else ('FAILED' if outcome=='FAILED' else 'UNKNOWN')
 row={'trial':number,'sample':index,'color':samples()[number-1].color,'identity':identity,'physical':physical,'outcome':outcome,'reason':reason,'recovery':recovery,'reset_complete':bool(rec.get('reset_complete')),'hold_duration_s':rec.get('hold_duration_s'),'release_error_mm':rec.get('release_error_mm'),'planning_wall_s':rec.get('planning_wall_s',{}),'wall_time_s':time.monotonic()-started,'before_cleanup':before,'after_cleanup':batch.boundary_diagnostics(),'memory_after_mib':batch.available_mib()}
 atomic(HERE/f'result_{number:02}.json',row);state['results'].append(row);state['in_progress']=None;state['next_trial']=number+1
 nxt=rec.get('next_sample');state['current_identity']=nxt.get('identity') if nxt else None
 if outcome!='SUCCESS' and state['automatic_recoveries']>=2:state['stopped']=state['stopped'] or 'Two automatic recoveries used'
 atomic(STATE,state);atomic(HERE/'summary.json',{'sequence':SEQUENCE,'attempted':len(state['results']),'complete':sum(x['outcome']=='SUCCESS' for x in state['results']),'physical_success':sum(x['physical']=='SUCCESS' for x in state['results']),'automatic_recoveries':state['automatic_recoveries'],'results':state['results']})
 print(json.dumps(row),flush=True)
 if state.get('stopped'):raise RuntimeError(state['stopped'])

def main():
 ap=argparse.ArgumentParser();ap.add_argument('mode',choices=['check','setup','trial','boundary']);ap.add_argument('--trial',type=int);a=ap.parse_args();watch=MemoryWatch(HERE/f'{a.mode}_{a.trial or 0}.memory.jsonl',lambda:'pilot preflight',rss_ceiling_mib=512);watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch;feedback=FeedbackMonitor(lambda _:None,lambda:'pilot boundary',HERE/'boundary_feedback.jsonl')
 try:
  backend=Backend(node,GazeboNode())
  if a.mode=='check':preflight(node,backend,feedback,OLD)
  elif a.mode=='setup':setup(node,backend,feedback)
  elif a.mode=='boundary':
   state=json.loads(STATE.read_text());w.require(not state.get('in_progress') and not state.get('stopped'),'Pilot not at a safe boundary')
   preflight(node,backend,feedback,state.get('current_identity'),allow_cancel_check=True)
  else:
   w.require(a.trial is not None and 1<=a.trial<=5,'Invalid trial');trial(node,backend,feedback,watch,a.trial)
 finally:
  if not getattr(feedback,'_pilot_closed',False):feedback.close()
  node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
