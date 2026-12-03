"""One bounded mass-only guarded joint-1 movement and return in empty Gazebo."""
import json,math,sys,time,os
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from moveit_msgs.srv import GetPlanningScene
import one_cycle as w
from guard_launcher import GuardProcess
from guard_client import attach_active
from memory_watch import MemoryWatch
from freshness import FeedbackMonitor,finite_slow
from robot_arm_control.planning_ground import ground_object

suffix=os.environ.get('BATCH18B_CASE_SUFFIX','');out=HERE/('guarded_small_move'+suffix+'.json');directory=HERE/('guarded_small_move'+suffix+'_guard')
if out.exists() or directory.exists():raise RuntimeError('Guarded small-move record exists; refusing repeat')
manifest=next((ROOT/'logs/sim-processes').glob('*.tsv'))
record={'events':[],'complete':False};watch=MemoryWatch(HERE/('guarded_small_move'+suffix+'.memory.jsonl'),lambda:'small guarded test',rss_ceiling_mib=512);watch.start();rclpy.init();node=w.PlanNode();feedback=None;guard=None;goalhandle=None;result=None

def save():out.write_text(json.dumps(record,indent=2,allow_nan=False)+'\n')
def require(x,m):
 if not x:raise RuntimeError(m)
try:
 expected=os.environ.get('BATCH18B_EXPECT_PROFILE','realistic_mass_only');require(w.read_profile(node)==expected,'Unexpected active robot profile')
 guard=attach_active(ROOT,expected) if os.environ.get('BATCH18B_ATTACH_STARTUP_GUARD')=='1' else GuardProcess(manifest,directory);node.actuator_guard=guard;node.actuator_guard_required=True
 feedback=FeedbackMonitor(lambda _:None,lambda:'small guarded test',HERE/('guarded_small_feedback'+suffix+'.jsonl'));feedback.wait_initial();snap=feedback.snapshot();now=time.monotonic()
 require(all(now-snap.get(k,0)<1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale preflight feedback')
 require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Arm not stationary')
 for controller in ('arm_controller','gripper_controller'):
  reply=node.call(CancelGoal,'/'+controller+'/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request())
  require(not reply.goals_canceling,'An unexpected action goal was active')
 scene=node.scene();require(not scene.robot_state.attached_collision_objects,'Unexpected attached object')
 require(not scene.world.collision_objects,'Unexpected MoveIt collision object; empty test scene required')
 vals=w.p.joint_values(scene.robot_state);arm=np.array([vals[n] for n in w.p.ARM]);grip=np.array([vals[n] for n in w.p.GRIPPER]);require(max(abs(grip))<.002,'Gripper not open')
 model,_=w.c.held.load_models(node.call,scene.robot_state);local=w.p.local_scene(scene,model);local.apply_collision_object(ground_object())
 target=arm.copy();joint_index=int(os.environ.get('BATCH18B_JOINT_INDEX','0'));require(0<=joint_index<5,'Invalid test joint');target[joint_index]+=.005
 def check(q):
  require(abs(q[0])<1.5708-math.radians(1),'Joint 1 limit');require(w.p.clear(local,w.p.state_at(scene.robot_state,q)),'Collision in private scene')
 paths=[w.p.timed_path([arm,target],w.p.ARM,3.),w.p.timed_path([target,arm],w.p.ARM,3.)]
 for path in paths:w.p.replay(path,check,.15,.60)
 record['preflight']={'arm':arm.tolist(),'gripper':grip.tolist(),'ground_validated':True,'profile':expected,'tested_joint':w.p.ARM[joint_index]};save()
 client=ActionClient(node,FollowJointTrajectory,'/arm_controller/follow_joint_trajectory');require(client.wait_for_server(timeout_sec=4),'Arm action unavailable')
 for index,path in enumerate(paths):
  watch.check();guard.check();events={'stage':'out' if index==0 else 'return','peak_tracking_error':0.,'feedback':0};record['events'].append(events);save()
  def cb(msg):
   errors=msg.feedback.error.positions
   if len(errors)!=5 or not all(math.isfinite(v) for v in errors):raise RuntimeError('Invalid action feedback')
   events['feedback']+=1;events['peak_tracking_error']=max(events['peak_tracking_error'],max(map(abs,errors)))
  goal=FollowJointTrajectory.Goal(trajectory=path);goal.path_tolerance=[JointTolerance(name=n,position=.02) for n in w.p.ARM]
  sent=guard.submit(node,client,goal,cb);goalhandle=sent.result();require(goalhandle.accepted,'Goal rejected');result=goalhandle.get_result_async();deadline=time.monotonic()+20
  while not result.done():
   rclpy.spin_once(node,timeout_sec=.02);guard.check();watch.check();require(time.monotonic()<deadline,'Action timed out');require(events['peak_tracking_error']<=.02,'Tracking limit exceeded')
  response=result.result();require(response.status==GoalStatus.STATUS_SUCCEEDED and response.result.error_code==0 and events['feedback']>0,'Controller did not report success')
  goalhandle=None;result=None;save()
 snap=feedback.snapshot();require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Final state not stationary');record['complete']=True;save()
except BaseException as exc:
 record['error']=str(exc);save()
 if goalhandle is not None and result is not None and not result.done():
  # Guard should already pause on fault; request cancellation without waiting indefinitely.
  goalhandle.cancel_goal_async()
 raise
finally:
 if feedback:feedback.close()
 if guard is not None and hasattr(guard,'close_at_verified_boundary') and not (directory/'emergency_latch.json').exists() and record['complete']:guard.close_at_verified_boundary()
 node.destroy_node();rclpy.shutdown();watch.close()
