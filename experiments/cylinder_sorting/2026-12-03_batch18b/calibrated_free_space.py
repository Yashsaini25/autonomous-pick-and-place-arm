"""One guarded pickup-approach and collision-checked return, no grasp."""
import json,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-03_batch17e'));sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy,pilot,one_cycle as w
from gz.transport import Node
from memory_watch import MemoryWatch
prep=json.loads((HERE/'calibrated_preparation.json').read_text());identity=prep['identity'];out=HERE/'calibrated_free_space.json'
if out.exists() or not prep['complete']:raise RuntimeError('Free-space stage already exists or preparation incomplete')
watch=MemoryWatch(HERE/'calibrated_free_space.memory.jsonl',lambda:'calibrated free-space',rss_ceiling_mib=512);watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch;cycle=None
try:
 cycle=pilot.PilotCycle(node,Node(),out,w.load(),13,cylinder_id=identity);cycle.pilot_next_sample=None;cycle.pilot_next_pick=None
 deadline=time.monotonic()+5
 while not cycle.trace.samples and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
 cycle.check_pose_feed(seated=True);_,_,_,pick,balance=cycle.prepare();cycle.grasp_axis=balance['axis'];scene=node.scene()
 current=cycle.execute('calibrated free-space approach',pick['transit'],scene,seated=True,free=True)
 obj=next(o for o in current.world.collision_objects if o.id==identity);checker=w.drop.ContactCheck(w.p.local_scene(current,cycle.preview.model))
 target=np.asarray(w.c.reset.INITIAL);path,_=w.p.plan_transit(node,current,obj,target,lambda q:checker(w.p.state_at(current.robot_state,q)),max_attempts=3)
 cycle.execute('calibrated free-space return',path,current,seated=True,free=True)
 error=float(max(abs(cycle.joints(node.scene())[0]-target)));w.require(error<=.002,'Saved-start return failed');cycle.record['saved_start_error_rad']=error;cycle.record['complete']=True;cycle.save()
except BaseException as exc:
 if cycle is not None:cycle.record['stop_reason']=str(exc);cycle.save()
 raise
finally:
 if cycle is not None:cycle.close()
 node.destroy_node();rclpy.shutdown();watch.close()
