"""Reconcile confirmed sample 12 spawn after Trial 11 readback timeout, without motion."""
import csv,json,os,time
from dataclasses import replace
from pathlib import Path
import rclpy
from action_msgs.srv import CancelGoal
from gz.transport import Node
import one_cycle as w
from freshness import FeedbackMonitor,finite_slow
from instance_backend import Backend
from identities import IdentityLedger
from scene_reconcile import wait_for
from batch_runner import atomic
from memory_watch import MemoryWatch
HERE=Path(__file__).parent;PATH=HERE/'progress.json';LOG=HERE/'trial11_recovery.jsonl'
def log(event):
 event['wall_unix_s']=time.time()
 with LOG.open('a') as f:f.write(json.dumps(event)+'\n');f.flush();os.fsync(f.fileno())
def main():
 state=json.loads(PATH.read_text());rows=list(csv.DictReader((HERE/'trials.csv').open()))
 w.require(state['next_sample']==12 and state.get('automatic_recoveries')==3 and not state.get('recovery_in_progress'),'Bad progress')
 w.require(state.get('stopped','').startswith('Gazebo world empty did not answer'),'Unexpected stop')
 w.require([int(r['trial']) for r in rows]==list(range(1,12)) and rows[-1]['outcome']=='ABORTED','Bad trial records')
 trial=json.loads((HERE/'trial_11.json').read_text());w.require(trial.get('drop',{}).get('contained') is True,'Drop not verified')
 ledger=IdentityLedger(HERE/'identities.json');items=ledger._load()['instances']
 pending=[k for k,v in items.items() if v.get('sample')==12 and v.get('state')=='spawn_pending']
 w.require(len(pending)==1,'Pending sample 12 identity ambiguous');identity=pending[0]
 events=[json.loads(line) for line in (HERE/'trial_11.trace.jsonl').read_text().splitlines()]
 w.require(any(e.get('operation')=='spawn' and e.get('identity')==identity and e.get('confirmed') is True for e in events),'Spawn response unconfirmed')
 sampler=w.SortingSampler(w.load()['baskets'])
 for _ in range(12):pick=sampler.draw()
 spec=replace(w.objects(w.load(),pick.x,pick.y,pick.color)[-1],name=identity)
 watch=MemoryWatch(HERE/'memory_samples.jsonl',lambda:'trial11 recovery');watch.start()
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch;gz=Node();feedback=None
 try:
  scene=node.scene();arm,grip=w.OneCycle.joints(scene)
  w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,'Arm not home and open')
  w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
  controls=w.controller_states(node);w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
  feedback=FeedbackMonitor(lambda _:None,lambda:'trial11 recovery',HERE/'trial11_recovery_feedback.jsonl');feedback.wait_initial()
  snap=feedback.snapshot();now=time.monotonic()
  w.require(all(now-snap.get(k,0)<=1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale feedback')
  w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Not stationary')
  for controller in ('arm_controller','gripper_controller'):
   response=node.call(CancelGoal,f'/{controller}/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request(),timeout=4.)
   w.require(not response.goals_canceling,'Unexpected active goal canceled; hold')
  backend=Backend(node,gz);names=wait_for(backend.gazebo_names,lambda ns:identity in ns,record=lambda e:log({'operation':'gazebo_names',**{k:str(v) for k,v in e.items()}}))
  w.require({n for n in names if n.startswith('sorting_cylinder')}=={identity},'Unexpected Gazebo cylinder')
  w.require(not any(n.startswith('sorting_cylinder') for n in backend.moveit_names()),'Unexpected MoveIt cylinder')
  fixtures=[s for s in w.objects(w.load()) if not s.cylinder];poses=w.read_poses(gz,{s.name for s in fixtures});world={o.id:o for o in scene.world.collision_objects}
  for f in fixtures:w.verify_pose(f.name,poses[f.name],f.xyz,f.yaw);w.verify_pose(f.name,world[f.name].pose,f.xyz,f.yaw)
  observed=wait_for(lambda:backend.verify_gazebo(spec),lambda x:x is not None)
  state.update(automatic_recoveries=4,recovery_in_progress=True);atomic(PATH,state);log({'event':'reserved','count':4,'identity':identity})
  w.require(backend.add_moveit(spec,observed),'MoveIt add unconfirmed; hold')
  wait_for(lambda:backend.verify_moveit(spec,observed),lambda _:True)
  w.require({n for n in backend.gazebo_names() if n.startswith('sorting_cylinder')}=={identity},'Gazebo changed')
  w.require({n for n in backend.moveit_names() if n.startswith('sorting_cylinder')}=={identity},'MoveIt mismatch')
  ledger.update(identity,state='active',unresolved_spawn=False)
  state.update(current_identity=identity,stopped=None,recovery_in_progress=False);atomic(PATH,state)
  log({'event':'complete','identity':identity,'sample':12,'count':4});print('Recovered sample 12:',identity,flush=True)
 finally:
  if feedback:feedback.close()
  node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
