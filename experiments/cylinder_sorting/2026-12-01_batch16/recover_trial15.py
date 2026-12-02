"""Recover the verified post-sort Trial 15 scene and prepare sample 16."""
import csv,json,math,os,time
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

HERE=Path(__file__).parent;PATH=HERE/'progress.json';LOG=HERE/'trial15_recovery.jsonl'
def log(event):
 event['wall_unix_s']=time.time()
 with LOG.open('a') as stream:stream.write(json.dumps(event)+'\n');stream.flush();os.fsync(stream.fileno())
def main():
 state=json.loads(PATH.read_text());rows=list(csv.DictReader((HERE/'trials.csv').open()))
 w.require(state['next_sample']==16 and state.get('stopped','').startswith('Interrupted during planning') and
           state.get('automatic_recoveries')==6 and not state.get('recovery_in_progress'),'Recovery precondition failed')
 w.require([int(x['trial']) for x in rows]==list(range(1,16)) and rows[-1]['outcome']=='ABORTED','Trial 15 record mismatch')
 trial=json.loads((HERE/'trial_15.json').read_text());identity=state['current_identity']
 w.require(not trial.get('stages') and trial.get('cylinder_identity')==identity,'Trial 15 pre-motion record not verified')
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
 node=w.PlanNode();feedback=None;gz=Node()
 try:
  scene=node.scene();arm,grip=w.OneCycle.joints(scene)
  w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,'Arm not home and open')
  w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
  controls=w.controller_states(node);w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
  feedback=FeedbackMonitor(lambda _:None,lambda:'trial7 recovery',HERE/'trial15_recovery_feedback.jsonl');feedback.wait_initial()
  snap=feedback.snapshot();now=time.monotonic()
  w.require(all(now-snap.get(k,0)<=1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale recovery feedback')
  w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Arm not stationary')
  for controller in ('arm_controller','gripper_controller'):
   response=node.call(CancelGoal,f'/{controller}/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request(),timeout=4.)
   w.require(not response.goals_canceling,'Unexpected active goal canceled; hold for review')
  backend=Backend(node,gz);ledger=IdentityLedger(HERE/'identities.json')
  w.require({n for n in backend.gazebo_names() if n.startswith('sorting_cylinder')}=={identity},'Gazebo cylinder mismatch')
  w.require({n for n in backend.moveit_names() if n.startswith('sorting_cylinder')}=={identity},'MoveIt cylinder mismatch')
  observed=w.read_poses(gz,{identity},settle_seconds=1.)[identity]
  world={o.id:o for o in scene.world.collision_objects};obj=world[identity]
  w.require(math.dist(w.xyz(observed),w.xyz(obj.pose))<=.0001,'Cylinder scene mismatch')
  w.require(math.dist(w.xyz(observed),trial['actual_pick_xyz_m'])<=.0002,'Cylinder moved from sampled pickup')
  fixtures=[s for s in w.objects(w.load()) if not s.cylinder]
  poses=w.read_poses(gz,{s.name for s in fixtures})
  for spec in fixtures:w.verify_pose(spec.name,poses[spec.name],spec.xyz,spec.yaw);w.verify_pose(spec.name,world[spec.name].pose,spec.xyz,spec.yaw)
  sampler=w.SortingSampler(w.load()['baskets'])
  for _ in range(16):next_pick=sampler.draw()
  new_spec=w.objects(w.load(),next_pick.x,next_pick.y,next_pick.color)[-1]
  proposed=deepcopy(scene);cylinder=next(x for x in proposed.world.collision_objects if x.id==identity)
  cylinder.pose=w.c.pose(*new_spec.xyz);model,_=w.c.held.load_models(node.call,proposed.robot_state)
  w.require(w.p.clear(w.p.local_scene(proposed,model),proposed.robot_state),'Sample 16 pose is not collision-free')
  state.update(recovery_in_progress=True);atomic(PATH,state)
  log({'operation':'recovery_reserved','count':6,'kind':'explicitly authorized manual recovery','old_identity':identity})
  manager=InstanceReset(backend,ledger,log);new=manager.reset(identity,new_spec,16)
  state.update(current_identity=new,stopped=None,recovery_in_progress=False);atomic(PATH,state)
  log({'operation':'recovery_complete','identity':new,'sample':16})
  print(json.dumps({'success':True,'identity':new,'sample':16,'color':next_pick.color,'automatic_recoveries':6},indent=2),flush=True)
 finally:
  if feedback:feedback.close()
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
