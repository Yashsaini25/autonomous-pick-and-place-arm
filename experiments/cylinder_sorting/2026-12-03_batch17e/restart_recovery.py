"""Controlled fallback for the explicitly recorded unconfirmed spawn.

One reserved recovery; old service hosts must terminate before a fresh identity
is used. All phases are journaled and any failure leaves the pilot stopped.
"""
import argparse,json,os,subprocess,sys,time
from dataclasses import replace
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'));sys.path.insert(0,str(HERE))
import rclpy,numpy as np
from gz.transport import Node as GazeboNode
import one_cycle as w,pilot
from identities import IdentityLedger
from instance_backend import Backend
from freshness import FeedbackMonitor
from memory_watch import MemoryWatch
from restore_cylinder_scene import live_restore

OLD='sorting_cylinder_20261129_014_7d30fff69a9e413aa0f0366a00b15b20'
def log(d):pilot.log({'recovery':'restart',**d})
def process_gone(pid):return not Path(f'/proc/{pid}').exists()
def command(args,watch):
 log({'event':'command_started','argv':args});p=subprocess.Popen(args,cwd=ROOT)
 try:
  while p.poll() is None:
   watch.check();time.sleep(1)
 except BaseException:
  p.terminate()
  try:p.wait(timeout=5)
  except subprocess.TimeoutExpired:p.kill();p.wait(timeout=5)
  raise
 log({'event':'command_finished','argv':args,'exit_code':p.returncode});w.require(p.returncode==0,'Restart command failed')
def preflight(identity,pick,allow_cancel_check=False):
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);n=w.PlanNode();feedback=FeedbackMonitor(lambda _:None,lambda:'restart preflight',HERE/'restart_feedback.jsonl')
 try:
  b=Backend(n,GazeboNode());pilot.preflight(n,b,feedback,identity,allow_cancel_check=allow_cancel_check)
  spec=pilot.mk_spec(pick,identity);pose=b.verify_gazebo(spec);b.verify_moveit(spec,pose)
 finally:feedback.close();n.destroy_node();rclpy.shutdown()
def restore_and_return(identity,watch,pick=None):
 # The existing scene-restoration function performs collision validation before
 # creating fixtures and the freshly allocated cylinder, and independent reads.
 if pick is None:pick=pilot.samples()[1]
 specs=w.objects(w.load(),pick.x,pick.y,pick.color);specs[-1]=replace(specs[-1],name=identity)
 live_restore(w.load(),specs,False)
 return_prepared_to_start(identity,watch,specs)

def return_prepared_to_start(identity,watch,specs,*,node=None):
 watch.check()
 if node is None:
  rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
 n=node if node is not None else w.PlanNode()
 n.memory_watch=watch;gz=GazeboNode();cycle=None
 try:
  profile=w.read_profile(n)
  if profile=='provisional_actuators':
   from guard_client import attach_active
   n.actuator_guard=attach_active(ROOT,profile);n.actuator_guard_required=True
   n.actuator_guard.check()
  scene=n.scene();arm,grip=w.OneCycle.joints(scene)
  w.require(max(abs(grip))<=.002 and not scene.robot_state.attached_collision_objects,'Restart gripper or attachment unsafe')
  w.require(all(w.controller_states(n).get(x)=='active' for x in w.CONTROLLERS),'Inactive controller after restart')
  names={x.name for x in specs};poses=w.read_poses(gz,names);world={x.id:x for x in scene.world.collision_objects}
  for s in specs:w.verify_pose(s.name,poses[s.name],s.xyz,s.yaw);w.verify_pose(s.name,world[s.name].pose,s.xyz,s.yaw)
  if max(abs(arm-w.c.reset.INITIAL))>.002:
   cycle=w.OneCycle.__new__(w.OneCycle);cycle.node=n;cycle.gz=gz;cycle.output=HERE/'restart_return.json';cycle.record={'stages':[],'tracking_trips':[]};cycle.cylinder_id=identity
   cycle.preview=w.drop.Preview(n,cylinder_id=identity);cycle.specs=specs;cycle.models=poses;cycle.fixture_ids=names-{identity};cycle.fixed={x:poses[x] for x in cycle.fixture_ids}
   cycle.trace=w.PoseTrace(gz,cycle.fixture_ids,cylinder_id=identity);cycle.arm_hold=None;cycle.feedback_error=None;cycle.arm_latest=None;cycle.carry_watch=None;cycle.held_xy_guard=None;cycle.held_gripper_target=None;cycle.executing=False;cycle.phase='restart recovery preflight'
   cycle.feedback=FeedbackMonitor(cycle.arm_state,lambda:cycle.phase,HERE/'restart_feedback.jsonl');cycle.feedback.wait_initial();deadline=time.monotonic()+5
   while not cycle.trace.samples and time.monotonic()<deadline:time.sleep(.05)
   cycle.check_pose_feed(seated=True);checker=w.drop.ContactCheck(w.p.local_scene(scene,cycle.preview.model));obj=world[identity]
   from action_msgs.srv import CancelGoal
   for controller in ('arm_controller','gripper_controller'):
    response=n.call(CancelGoal,f'/{controller}/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request(),timeout=4.)
    w.require(not response.goals_canceling,'Unexpected active goal canceled during restart boundary; hold')
   path,_=w.p.plan_transit(n,scene,obj,np.asarray(w.c.reset.INITIAL),lambda q:checker(w.p.state_at(scene.robot_state,q)),max_attempts=3)
   w.p.replay(w.time_free_space(path),lambda q:checker(w.p.state_at(scene.robot_state,q)),.15,.60)
   cycle.execute('restart recovery OMPL return',path,scene,free=True,seated=True)
   cycle.record['saved_start_error_rad']=float(max(abs(cycle.joints(n.scene())[0]-w.c.reset.INITIAL)));cycle.save()
   w.require(cycle.record['saved_start_error_rad']<=.002,'Restart return outside saved-start tolerance')
 finally:
  if cycle is not None:
   if hasattr(cycle,'feedback'):cycle.feedback.close()
   if hasattr(cycle,'trace'):cycle.trace.close()
  if node is None:n.destroy_node();rclpy.shutdown()
def main(resume_stopped=False):
 state=json.loads(pilot.STATE.read_text());ledger=IdentityLedger(pilot.LEDGER);item=ledger._load()['instances'][OLD]
 if resume_stopped:
  w.require(state.get('next_trial')==2 and state.get('in_progress')=='restart_recovery' and state.get('automatic_recoveries')==1 and state.get('stopped','').startswith('Spawn or MoveIt add was unconfirmed') and item.get('unresolved_spawn'),'Stopped-restart recovery preconditions failed')
  w.require(all(process_gone(pid) for pid in (6819,7057,7070)),'An old service-hosting process remains')
  for name in ('gz-sim-main','move_group'):
   w.require(subprocess.run(['pgrep','-x',name],stdout=subprocess.DEVNULL).returncode==1,f'Unexpected {name} process exists')
  log({'event':'stopped_restart_verified','old_pids':[6819,7057,7070]})
 else:
  w.require(state.get('next_trial')==2 and not state.get('in_progress') and state.get('automatic_recoveries',0)<2 and state.get('stopped','').startswith('Spawn or MoveIt add was unconfirmed') and item.get('unresolved_spawn'),'Restart recovery preconditions failed')
  preflight(OLD,pilot.samples()[1]);state['automatic_recoveries']+=1;state['in_progress']='restart_recovery';pilot.atomic(pilot.STATE,state);log({'event':'recovery_reserved','count':state['automatic_recoveries'],'old_identity':OLD})
 watch=MemoryWatch(HERE/'restart.memory.jsonl',lambda:'restart recovery',rss_ceiling_mib=512);watch.start()
 try:
  if resume_stopped:oldpids=[6819]
  else:
   oldpids=[int(p) for p in subprocess.check_output(['pgrep','-x','gz-sim-main'],text=True).split()];w.require(oldpids,'Old Gazebo service process not identified')
   command([str(ROOT/'scripts/stop_sim.sh')],watch)
   w.require(all(process_gone(pid) for pid in oldpids),'Old service process still exists')
  ledger.update(OLD,state='retired',unresolved_spawn=False);log({'event':'old_service_terminated','old_pids':oldpids})
  command([str(ROOT/'scripts/start_sim.sh'),'--no-scene'],watch)
  identity=ledger.reserve(14);ledger.update(identity,state='spawn_pending');log({'event':'fresh_identity_reserved','identity':identity})
  restore_and_return(identity,watch);ledger.update(identity,state='active',unresolved_spawn=False);preflight(identity,pilot.samples()[1],allow_cancel_check=True);watch.check()
  # Independent fresh process will check the complete boundary before a trial.
  state['resolved_scene_operation']={**state.get('pending_scene_operation',{}),'resolution':'old Gazebo service process terminated; old identity retired'}
  state.pop('pending_scene_operation',None)
  state.update(current_identity=identity,stopped=None,in_progress=None);pilot.atomic(pilot.STATE,state);log({'event':'restart_recovery_complete','identity':identity,'sample':14})
 finally:watch.close()
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--resume-stopped',action='store_true');args=parser.parse_args()
 try:main(args.resume_stopped)
 except BaseException as error:log({'event':'restart_recovery_stop','error':str(error)});raise
