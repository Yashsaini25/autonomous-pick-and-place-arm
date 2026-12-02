"""Call unmodified runtime Preview.pickup once for one seeded sample, plan-only."""
import argparse,json,sys,time
from pathlib import Path
import rclpy
from rclpy.serialization import serialize_message
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import one_cycle as w
from memory_watch import MemoryWatch

def main():
 ap=argparse.ArgumentParser();ap.add_argument('sample',type=int);args=ap.parse_args();state=json.loads((ROOT/'experiments/cylinder_sorting/2026-12-01_batch16/progress.json').read_text());sampler=w.SortingSampler(w.load()['baskets'])
 for _ in range(args.sample):pick=sampler.draw()
 watch=MemoryWatch(HERE/'planning_memory.jsonl',lambda:f'default preview {args.sample}');watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch
 try:
  preview=w.drop.Preview(node,cylinder_id=state['current_identity']);fixtures=[o for o in preview.live.world.collision_objects if o.id.startswith('sorting_bin_')];start=time.monotonic();record={'sample':args.sample,'xyz':[pick.x,pick.y,.05]}
  import planning_diagnostics
  planning_diagnostics.install(w.c,HERE/f'default_{args.sample:02}.planning.jsonl')
  original_task=w.c.task_pick;original_replay=w.p.replay;counter=[0];replay=[0]
  def captured_task(node_,scene,model,geometry,target,grasp):
   counter[0]+=1;replay[0]=0;prefix=f'default_{args.sample:02}_candidate_{counter[0]:02}'
   (HERE/f'{prefix}.scene.cdr').write_bytes(serialize_message(scene))
   (HERE/f'{prefix}.grasp.json').write_text(json.dumps({'axis':grasp['axis'].tolist(),'angle_rad':float(grasp['angle']),'ik_rad':grasp['arm'].tolist(),'tool_xyz':grasp['tool_xyz'].tolist(),'close':float(grasp['close'])},indent=2)+'\n')
   return original_task(node_,scene,model,geometry,target,grasp)
  def captured_replay(trajectory,inspect,*options):
   replay[0]+=1;name=f'default_{args.sample:02}_candidate_{counter[0]:02}_trajectory_{replay[0]:02}.cdr'
   (HERE/name).write_bytes(serialize_message(trajectory));return original_replay(trajectory,inspect,*options)
  w.c.task_pick=captured_task;w.p.replay=captured_replay
  try:
   result=preview.pickup(pick.x,pick.y,fixtures);record.update(valid=True,angle_rad=float(result[4]['angle']),ik_rad=result[4]['arm'].tolist())
  except w.c.Rejected as exc:record.update(valid=False,reason=str(exc))
  record['wall_s']=time.monotonic()-start;(HERE/f'default_{args.sample:02}.json').write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record),flush=True)
 finally:node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
