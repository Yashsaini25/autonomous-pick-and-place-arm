"""Checked opening and reset after sample 12 pre-execution path rejection."""
import csv,json,time
from pathlib import Path
import rclpy
from action_msgs.srv import CancelGoal
from gz.transport import Node
import one_cycle as w
from batch_runner import atomic
from freshness import finite_slow
from memory_watch import MemoryWatch
HERE=Path(__file__).parent;PATH=HERE/'progress.json'
def main():
 state=json.loads(PATH.read_text());rows=list(csv.DictReader((HERE/'trials.csv').open()))
 w.require(state['next_sample']==13 and state.get('stopped')=='collision' and state['automatic_recoveries']==4 and not state.get('recovery_in_progress'),'Bad progress')
 w.require([int(r['trial']) for r in rows]==list(range(1,13)) and rows[-1]['outcome']=='ABORTED','Bad records')
 trial=json.loads((HERE/'trial_12.json').read_text());stages=trial['stages']
 w.require(trial['cylinder_identity']==state['current_identity'] and stages[0]['stage']=='0.025 rad pre-close' and stages[0].get('success') and stages[1].get('validation_failure')=='collision' and not stages[1].get('success'),'Not a verified pre-execution rejection')
 watch=MemoryWatch(HERE/'memory_samples.jsonl',lambda:'trial12 recovery');watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch;cycle=None
 try:
  cycle=w.OneCycle(node,Node(),HERE/'trial12_recovery.json',w.load(),11,cylinder_id=state['current_identity'],recovery_preclosed=True)
  snap=cycle.feedback.snapshot();now=time.monotonic()
  w.require(all(now-snap.get(k,0)<=1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale feedback')
  w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Not stationary')
  for controller in ('arm_controller','gripper_controller'):
   response=node.call(CancelGoal,f'/{controller}/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request(),timeout=4.)
   w.require(not response.goals_canceling,'Unexpected active goal canceled; hold')
  cutoff=time.monotonic()+5.
  while not cycle.trace.samples and time.monotonic()<cutoff:rclpy.spin_once(node,timeout_sec=.05)
  cycle.check_pose_feed(seated=True)
  state.update(automatic_recoveries=5,recovery_in_progress=True);atomic(PATH,state)
  cycle.event({'event':'recovery_reserved','count':5})
  scene=cycle.sync(cycle.cylinder_pose())
  opening=w.drop.ContactCheck(w.p.local_scene(scene,cycle.preview.model))
  scene=cycle.execute('automatic recovery opening',cycle.grip_path(scene,1.),scene,collision=opening,seated=True)
  cycle.respawn_next();next_=cycle.record['next_sample']
  state.update(current_identity=next_['identity'],stopped=None,recovery_in_progress=False);atomic(PATH,state)
  cycle.event({'event':'recovery_complete','count':5,'identity':next_['identity']});print('Recovered sample 13',next_,flush=True)
 finally:
  if cycle:cycle.close()
  node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
