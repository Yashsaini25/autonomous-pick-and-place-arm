"""Planning-only reconstruction; no action execution or scene mutation."""
import json,time
from pathlib import Path
import rclpy
import one_cycle as w
from memory_watch import MemoryWatch
import planning_diagnostics
HERE=Path(__file__).parent

def main():
 state=json.loads((HERE/'progress.json').read_text());identity=state['current_identity']
 assert state['next_sample']==11 and state['automatic_recoveries']==3 and state['stopped']
 watch=MemoryWatch(HERE/'memory_samples.jsonl',lambda:'sample 10 planning reconstruction');watch.start()
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch
 try:
  scene=node.scene();preview=w.drop.Preview(node,cylinder_id=identity)
  fixtures=[o for o in scene.world.collision_objects if o.id.startswith('sorting_bin_')]
  obj=next(o for o in scene.world.collision_objects if o.id==identity)
  planning_diagnostics.install(w.c,HERE/'trial10_reconstructed_collision.jsonl')
  start=time.time();result={'reconstruction':True,'identity':identity,'measured_xyz':[obj.pose.position.x,obj.pose.position.y,obj.pose.position.z],'wall_unix_s':start}
  try:
   pickup=preview.pickup(obj.pose.position.x,obj.pose.position.y,fixtures)
   result.update(valid=True,grasp_angle_rad=float(pickup[4]['angle']),grasp_axis=pickup[4]['axis'].tolist())
  except w.c.Rejected as exc:result.update(valid=False,reason=str(exc))
  result['duration_s']=time.time()-start
  (HERE/'trial10_reconstruction.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
 finally:node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
