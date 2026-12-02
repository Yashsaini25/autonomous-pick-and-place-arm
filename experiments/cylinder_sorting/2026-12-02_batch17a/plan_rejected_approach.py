"""Plan only to a rejected sample-10 descent start; no execution."""
import json,sys,time
from pathlib import Path
from copy import deepcopy
import numpy as np,rclpy
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import PlanningScene
from trajectory_msgs.msg import JointTrajectory
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import one_cycle as w
from memory_watch import MemoryWatch

def main():
 watch=MemoryWatch(HERE/'planning_memory.jsonl',lambda:'rejected descent approach');watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch
 try:
  scene=deserialize_message((HERE/'planning_10_bins.cdr').read_bytes(),PlanningScene);traj=deserialize_message((HERE/'trajectory_10_bins_01_01.cdr').read_bytes(),JointTrajectory)
  model,_=w.c.held.load_models(node.call,scene.robot_state);_,jaw=w.p.load_pick_inputs();scene.robot_state=w.p.state_at(scene.robot_state,w.c.reset.INITIAL,jaw(1.-.025/1.14));node.private_world=[deepcopy(o) for o in scene.world.collision_objects]
  local=w.p.local_scene(scene,model);checker=w.c.Check(local);target=next(o for o in scene.world.collision_objects if o.id.startswith('sorting_cylinder_'));start=time.monotonic();result={}
  try:
   path,_=w.p.plan_transit(node,scene,target,np.asarray(traj.points[0].positions),lambda q:checker(w.p.state_at(scene.robot_state,q)),max_attempts=2)
   (HERE/'sample10_rejected_start_approach.cdr').write_bytes(serialize_message(path));result={'valid':True,'waypoints':len(path.points)}
  except (w.c.Rejected,RuntimeError) as e:result={'valid':False,'reason':str(e)}
  result['wall_s']=time.monotonic()-start;(HERE/'sample10_rejected_start_approach.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
 finally:node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
