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
from memory_watch import MemoryWatch
from freshness import FeedbackMonitor,finite_slow
from robot_arm_control.planning_ground import ground_object

suffix=os.environ.get('BATCH18B_CASE_SUFFIX','');out=HERE/('guarded_fault_test'+suffix+'.json');directory=HERE/('guarded_fault_test'+suffix+'_guard')
if out.exists() or directory.exists():raise RuntimeError('Guarded small-move record exists; refusing repeat')
manifest=next((ROOT/'logs/sim-processes').glob('*.tsv'))
record={'events':[],'complete':False};watch=MemoryWatch(HERE/('guarded_fault_test'+suffix+'.memory.jsonl'),lambda:'small guarded test',rss_ceiling_mib=512);watch.start();rclpy.init();node=w.PlanNode();feedback=None;guard=None;goalhandle=None;result=None

def save():out.write_text(json.dumps(record,indent=2,allow_nan=False)+'\n')
def require(x,m):
 if not x:raise RuntimeError(m)
try:
 require(w.read_profile(node)=='realistic_mass_only','Unexpected active robot profile')
 os.environ['BATCH18B_TEST_INJECTION']='1';guard=GuardProcess(manifest,directory);node.actuator_guard=guard;node.actuator_guard_required=True
 feedback=FeedbackMonitor(lambda _:None,lambda:'small guarded test',HERE/('guarded_fault_feedback'+suffix+'.jsonl'));feedback.wait_initial();snap=feedback.snapshot();now=time.monotonic()
 require(all(now-snap.get(k,0)<1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale preflight feedback')
 require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Arm not stationary')
 for controller in ('arm_controller','gripper_controller'):
  reply=node.call(CancelGoal,'/'+controller+'/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request())
  require(not reply.goals_canceling,'An unexpected action goal was active')
 scene=node.scene();require(not scene.robot_state.attached_collision_objects,'Unexpected attached object')
 require(not scene.world.collision_objects,'Unexpected MoveIt collision object; empty test scene required')
 vals=w.p.joint_values(scene.robot_state);arm=np.array([vals[n] for n in w.p.ARM]);grip=np.array([vals[n] for n in w.p.GRIPPER]);require(max(abs(grip))<.002,'Gripper not open')
 model,_=w.c.held.load_models(node.call,scene.robot_state);local=w.p.local_scene(scene,model);local.apply_collision_object(ground_object())
 target=arm.copy();target[0]+=.005
 def check(q):
  require(abs(q[0])<1.5708-math.radians(1),'Joint 1 limit');require(w.p.clear(local,w.p.state_at(scene.robot_state,q)),'Collision in private scene')
 paths=[w.p.timed_path([arm,target],w.p.ARM,3.),w.p.timed_path([target,arm],w.p.ARM,3.)]
 for path in paths:w.p.replay(path,check,.15,.60)
 record['preflight']={'arm':arm.tolist(),'gripper':grip.tolist(),'ground_validated':True,'profile':'realistic_mass_only'};save()
 client=ActionClient(node,FollowJointTrajectory,'/arm_controller/follow_joint_trajectory');require(client.wait_for_server(timeout_sec=4),'Arm action unavailable')
 path=w.p.timed_path([arm,target],w.p.ARM,8.)
 w.p.replay(path,check,.15,.60)
 events={'stage':'injected fault during active goal','peak_tracking_error':0.,'feedback':0};record['events'].append(events);save()
 def cb(msg):
  errors=msg.feedback.error.positions
  if len(errors)!=5 or not all(math.isfinite(v) for v in errors):raise RuntimeError('Invalid action feedback')
  events['feedback']+=1;events['peak_tracking_error']=max(events['peak_tracking_error'],max(map(abs,errors)))
 goal=FollowJointTrajectory.Goal(trajectory=path);goal.path_tolerance=[JointTolerance(name=n,position=.02) for n in w.p.ARM]
 if os.environ.get('BATCH18B_FAULT_MODE')=='admission':
  class InjectingClient:
   def send_goal_async(self,goal,feedback_callback):
    future=client.send_goal_async(goal,feedback_callback=feedback_callback)
    (directory/'test_inject_fault').write_text('test fault while admission lock held\n')
    time.sleep(.3)  # Test-only delay extends the in-flight admission window.
    return future
  sending_client=InjectingClient()
 else:sending_client=client
 sent=guard.submit(node,sending_client,goal,cb);goalhandle=sent.result();require(goalhandle.accepted,'Goal rejected');result=goalhandle.get_result_async();deadline=time.monotonic()+5
 if os.environ.get('BATCH18B_FAULT_MODE')!='admission':
  while events['feedback']<3 and not result.done() and time.monotonic()<deadline:
   rclpy.spin_once(node,timeout_sec=.02);watch.check();guard.check()
  require(events['feedback']>=3 and not result.done(),'No active trajectory with fresh feedback')
  if os.environ.get('BATCH18B_FAULT_MODE')=='stale':
   (directory/'test_drop_joint_feedback').write_text('drop joint-state callbacks during active goal\n')
  else:(directory/'test_inject_fault').write_text('inject stale feedback fault after goal accepted\n')
 deadline=time.monotonic()+12
 while time.monotonic()<deadline and guard.process.poll() is None:rclpy.spin_once(node,timeout_sec=.02)
 require(guard.process.poll() is not None,'Guard did not stop after injected fault')
 guard_events=[json.loads(line) for line in (directory/'guard_events.jsonl').read_text().splitlines()]
 pause=next((x for x in guard_events if x.get('event')=='pause_result'),None)
 cancel=next((x for x in guard_events if x.get('event')=='cancellation_result'),None)
 require(pause and pause['confirmation']['verified'],'Physics pause not independently confirmed')
 if os.environ.get('BATCH18B_FAULT_MODE')=='stale':
  fault=next((x for x in guard_events if x.get('event')=='fault_latched'),None);require(fault and 'stale' in fault['reason'],'Actual stale feedback was not detected')
 if os.environ.get('BATCH18B_TEST_DELAY_CANCEL')=='1':
  require(cancel and cancel['wall_unix_s'] > pause['wall_unix_s'] + 1.,'Test did not keep cancellation unconfirmed until after pause')
 else:require(cancel and cancel['result']['arm_controller'] and cancel['result']['arm_controller']['goals_canceling']>=1,'Active arm cancellation was not acknowledged')
 try:guard.check();raise RuntimeError('Faulted guard unexpectedly allowed motion')
 except RuntimeError as exc:require('latched' in str(exc),'Unexpected guard rejection: '+str(exc))
 record['pause']=pause;record['cancel']=cancel;record['complete']=True;save();goalhandle=None;result=None

except BaseException as exc:
 record['error']=str(exc);save()
 if goalhandle is not None and result is not None and not result.done():
  # Guard should already pause on fault; request cancellation without waiting indefinitely.
  goalhandle.cancel_goal_async()
 raise
finally:
 if feedback:feedback.close()
 if guard is not None and not (directory/'emergency_latch.json').exists() and record['complete']:guard.close_at_verified_boundary()
 node.destroy_node();rclpy.shutdown();watch.close()
