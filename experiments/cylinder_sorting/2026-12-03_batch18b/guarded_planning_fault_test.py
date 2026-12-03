"""Test-only injected fault concurrent with a real plan-only MoveGroup call."""
import json,os,sys,threading,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints,JointConstraint
import one_cycle as w
from guard_launcher import GuardProcess
from memory_watch import MemoryWatch
suffix=os.environ.get('BATCH18B_CASE_SUFFIX','');out=HERE/('guarded_planning_fault_test'+suffix+'.json');directory=HERE/('guarded_planning_fault'+suffix+'_guard')
if out.exists() or directory.exists():raise RuntimeError('Planning fault record exists')
manifest=next((ROOT/'logs/sim-processes').glob('*.tsv'));watch=MemoryWatch(HERE/('guarded_planning_fault'+suffix+'.memory.jsonl'),lambda:'planning fault',rss_ceiling_mib=512);watch.start();rclpy.init();node=w.PlanNode();node.memory_watch=watch;node.private_world=[];guard=None;record={}
try:
 if w.read_profile(node)!='realistic_mass_only':raise RuntimeError('Wrong model')
 os.environ['BATCH18B_TEST_INJECTION']='1';guard=GuardProcess(manifest,directory);node.actuator_guard=guard
 scene=node.scene();values=w.p.joint_values(scene.robot_state);target=[values[n] for n in w.p.ARM];target[0]+=.1
 goal=MoveGroup.Goal();goal.planning_options.plan_only=True;goal.planning_options.planning_scene_diff.is_diff=True;goal.planning_options.planning_scene_diff.robot_state.is_diff=True;goal.request.group_name='arm';goal.request.pipeline_id='ompl';goal.request.start_state=scene.robot_state;goal.request.allowed_planning_time=5.;goal.request.num_planning_attempts=2
 goal.request.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=n,position=float(q),tolerance_above=.0004,tolerance_below=.0004,weight=1.) for n,q in zip(w.p.ARM,target)])]
 gate=threading.Event()
 def inject():
  gate.wait();time.sleep(.01);record['injection_monotonic']=time.monotonic();(directory/'test_inject_fault').write_text('test stale during plan-only call\n')
 thread=threading.Thread(target=inject);thread.start();record['plan_start']=time.monotonic();gate.set()
 try:response=node.action(MoveGroup,'/move_action',goal,timeout=10.);record['planning_completed']=True
 except Exception as e:record['planning_error']=str(e)
 record['plan_end']=time.monotonic();thread.join(2);deadline=time.monotonic()+12
 while guard.process.poll() is None and time.monotonic()<deadline:time.sleep(.05)
 events=[json.loads(x) for x in (directory/'guard_events.jsonl').read_text().splitlines()];pause=next((x for x in events if x.get('event')=='pause_result'),None)
 record['pause']=pause;record['overlapped']=record['plan_start']<=record.get('injection_monotonic',0)<=record['plan_end'];record['complete']=bool(pause and pause['confirmation']['verified'] and record['overlapped'])
 out.write_text(json.dumps(record,indent=2)+'\n')
 if not record['complete']:raise RuntimeError('Blocking-plan overlap or independent pause not established')
finally:
 if not out.exists():out.write_text(json.dumps(record,indent=2)+'\n')
 node.destroy_node();rclpy.shutdown();watch.close()
