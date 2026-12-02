"""One bounded stationary recovery from Trial 6 feedback abort to sample 7."""
import csv,json,os,time
from copy import deepcopy
from pathlib import Path
import rclpy
from action_msgs.srv import CancelGoal
from gz.transport import Node
import one_cycle as w
from freshness import FeedbackMonitor,finite_slow
from instance_backend import Backend
from instance_reset import InstanceReset
from identities import IdentityLedger
from batch_runner import atomic

HERE=Path(__file__).parent;PATH=HERE/'progress.json';LOG=HERE/'trial6_recovery.jsonl'
def log(event):
 event['wall_unix_s']=time.time()
 with LOG.open('a') as stream:stream.write(json.dumps(event)+'\n');stream.flush();os.fsync(stream.fileno())
def main():
 state=json.loads(PATH.read_text());rows=list(csv.DictReader((HERE/'trials.csv').open()))
 w.require(state['next_sample']==7 and state.get('stopped')=='Lost Gazebo cylinder feedback.' and
           state.get('automatic_recoveries')==0 and not state.get('recovery_in_progress'),'Recovery precondition failed')
 w.require([int(x['trial']) for x in rows]==list(range(1,7)) and rows[-1]['outcome']=='ABORTED','Trial 6 record mismatch')
 trial=json.loads((HERE/'trial_06.json').read_text())
 w.require(not trial.get('stages') and trial.get('cylinder_identity')==state.get('current_identity'),'Trial 6 was not a pre-motion abort')
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
 node=w.PlanNode();feedback=None;gz=Node()
 try:
  scene=node.scene();arm,grip=w.OneCycle.joints(scene)
  w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,'Arm not home and open')
  w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
  controls=w.controller_states(node);w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
  feedback=FeedbackMonitor(lambda _:None,lambda:'trial6 recovery',HERE/'trial6_recovery_feedback.jsonl');feedback.wait_initial()
  snap=feedback.snapshot();now=time.monotonic()
  w.require(all(now-snap.get(k,0)<=1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale recovery feedback')
  w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Arm not stationary')
  for controller in ('arm_controller','gripper_controller'):
   response=node.call(CancelGoal,f'/{controller}/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request(),timeout=4.)
   w.require(not response.goals_canceling,'Unexpected active goal canceled; hold for review')
  backend=Backend(node,gz);identity=state['current_identity'];ledger=IdentityLedger(HERE/'identities.json')
  w.require({n for n in backend.gazebo_names() if n.startswith('sorting_cylinder')}=={identity},'Gazebo cylinder mismatch')
  w.require({n for n in backend.moveit_names() if n.startswith('sorting_cylinder')}=={identity},'MoveIt cylinder mismatch')
  sampler=w.SortingSampler(w.load()['baskets'])
  for _ in range(6):old=sampler.draw()
  next_pick=sampler.draw()
  old_spec=__import__('dataclasses').replace(w.objects(w.load(),old.x,old.y,old.color)[-1],name=identity)
  observed=backend.verify_gazebo(old_spec);backend.verify_moveit(old_spec,observed)
  fixtures=[s for s in w.objects(w.load()) if not s.cylinder]
  poses=w.read_poses(gz,{s.name for s in fixtures});world={o.id:o for o in scene.world.collision_objects}
  for spec in fixtures:w.verify_pose(spec.name,poses[spec.name],spec.xyz,spec.yaw);w.verify_pose(spec.name,world[spec.name].pose,spec.xyz,spec.yaw)
  new_spec=w.objects(w.load(),next_pick.x,next_pick.y,next_pick.color)[-1]
  proposed=deepcopy(scene);cylinder=next(x for x in proposed.world.collision_objects if x.id==identity)
  cylinder.pose=w.c.pose(*new_spec.xyz);model,_=w.c.held.load_models(node.call,proposed.robot_state)
  w.require(w.p.clear(w.p.local_scene(proposed,model),proposed.robot_state),'Sample 7 pose is not collision-free')
  state.update(automatic_recoveries=1,recovery_in_progress=True);atomic(PATH,state)
  log({'operation':'recovery_reserved','count':1,'old_identity':identity})
  manager=InstanceReset(backend,ledger,log);new=manager.reset(identity,new_spec,7)
  state.update(current_identity=new,stopped=None,recovery_in_progress=False);atomic(PATH,state)
  log({'operation':'recovery_complete','identity':new,'sample':7})
  print(json.dumps({'success':True,'identity':new,'sample':7,'color':next_pick.color,'automatic_recoveries':1},indent=2),flush=True)
 finally:
  if feedback:feedback.close()
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
