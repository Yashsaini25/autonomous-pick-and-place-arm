"""Planning-only carry verification for a previously recorded candidate."""
import argparse,json,math,os,sys,time,inspect
from pathlib import Path
from copy import deepcopy
import numpy as np,rclpy
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import one_cycle as w
from memory_watch import MemoryWatch

def main():
 ap=argparse.ArgumentParser();ap.add_argument('sample',type=int);args=ap.parse_args();n=args.sample
 progress=json.loads((ROOT/'experiments/cylinder_sorting/2026-12-01_batch16/progress.json').read_text());identity=progress['current_identity']
 data=[json.loads(l) for l in (HERE/f'cap45_reproduce_{n:02}_bins.jsonl').read_text().splitlines()];passed=[e for e in data if e.get('event')=='candidate_finished' and e.get('valid')]
 if not passed:print('no baseline passing pickup');return
 goal=passed[-1];watch=MemoryWatch(HERE/'planning_memory.jsonl',lambda:f'carry validation {n}');watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch
 try:
  preview=w.drop.Preview(node,cylinder_id=identity);sampler=w.SortingSampler(w.load()['baskets'])
  for _ in range(n):pick=sampler.draw()
  specs=w.objects(w.load(),pick.x,pick.y,pick.color);destination=next(s for s in specs if s.floor_z_m is not None and s.color==pick.color)
  fixtures=[o for o in preview.live.world.collision_objects if o.id.startswith('sorting_bin_')];target=w.c.cylinder(pick.x,pick.y);target.id=identity
  scene=w.c.scene_with(preview.live,preview.table,target,*fixtures,omit=preview.replaced);scene.robot_state=preview.initial
  node.private_world=[deepcopy(o) for o in (preview.table,target,*fixtures)]
  center=np.array([pick.x,pick.y,.05]);natural=math.atan2(pick.y,pick.x)-math.radians(65);match=None
  for c in preview.geometry.candidates(center,natural,math.radians(44.96)):
   watch.check()
   if not c[1] or c[0]>.00015:continue
   try:b=preview.geometry.balance(center,c,math.radians(44.96))
   except ValueError:continue
   if max(abs(b['arm']-np.array(goal['ik_rad'])))<1e-5:match=b;break
  if match is None:raise RuntimeError('Previously recorded balanced candidate could not be reproduced')
  start=time.monotonic();source=inspect.getsource(w.c.task_pick).replace('math.radians(42.)','math.radians(45.)');namespace=dict(w.c.__dict__);exec(compile(source,'<private_cap45>','exec'),namespace);res=namespace['task_pick'](node,scene,preview.model,preview.geometry,target,match)
  attached=res['attached'];q=np.asarray(res['lifts'][-1].points[-1].positions);state=w.p.state_at(preview.initial,q,preview.jaw(match['close']));state.attached_collision_objects=[attached]
  ik=w.drop.CylinderIK(preview.kin,w.p.pose_transform(attached.object.pose));pickup=(ik,q,state,res,match)
  record,_=preview.evaluate((0,0,*destination.xyz[:2]),pickup,fixtures,destination.yaw)
  result={'sample':n,'recorded_candidate':goal['candidate'],'pickup_valid':True,'carry_full_preview':record['full_preview'],'carry_reason':record.get('reason'),'wall_s':time.monotonic()-start,'carry':record}
  (HERE/f'cap45_carry_{n:02}.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps(result),flush=True)
 finally:node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
