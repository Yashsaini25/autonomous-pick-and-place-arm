"""Capture private scene snapshots only; no Gazebo or MoveIt scene writes."""
import json,sys,time
from pathlib import Path
from copy import deepcopy
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import one_cycle as w
import rclpy
from rclpy.serialization import serialize_message
from shape_msgs.msg import SolidPrimitive

def save(path,msg):path.write_bytes(serialize_message(msg))
def main():
 w.available_memory();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode()
 try:
  scene=node.scene();scene.is_diff=False
  progress=json.loads((ROOT/'experiments/cylinder_sorting/2026-12-01_batch16/progress.json').read_text()); current=progress['current_identity']
  sampler=w.SortingSampler(w.load()['baskets']);picks=[sampler.draw() for _ in range(19)]
  for sample in (8,10,12,13,14,16,17,18,19):
   spec=picks[sample-1]; target=w.c.cylinder(spec.x,spec.y);target.id='diagnostic_cylinder'
   for with_bins in (False,True):
    msg=deepcopy(scene);msg.world.collision_objects=[o for o in msg.world.collision_objects if o.id!=current and (with_bins or not o.id.startswith('sorting_bin_'))];msg.world.collision_objects.append(target)
    save(HERE/f'sample_{sample:02}_{"bins" if with_bins else "no_bins"}.cdr',msg)
  control=deepcopy(scene);save(HERE/'control_valid.cdr',control)
  invalid=deepcopy(scene);invalid.world.collision_objects.append(w.c.shape('diagnostic_obstacle',(0.,0.,0.2),SolidPrimitive.BOX,(2.,2.,2.),0.));save(HERE/'control_invalid.cdr',invalid)
  print('saved private scenes; available memory checked',flush=True)
 finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
