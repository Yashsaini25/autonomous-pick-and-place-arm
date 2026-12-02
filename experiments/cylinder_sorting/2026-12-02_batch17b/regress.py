"""Private planning-only comparison. Never sends controller goals."""
import argparse,json,math,os,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy
import one_cycle as w
import candidate_planner
from memory_watch import MemoryWatch

def main():
 ap=argparse.ArgumentParser();ap.add_argument('sample',type=int);ap.add_argument('mode',choices=['baseline','improved']);ap.add_argument('--tag',default='');ap.add_argument('--force-first-carry-rejection',action='store_true');a=ap.parse_args()
 state=json.loads((ROOT/'experiments/cylinder_sorting/2026-12-01_batch16/progress.json').read_text());sampler=w.SortingSampler(w.load()['baskets'])
 for _ in range(a.sample):pick=sampler.draw()
 suffix=('_'+a.tag) if a.tag else '';stem=f'{a.sample:02}_{a.mode}{suffix}'
 path=HERE/f'{stem}.json';evidence=HERE/f'{stem}_evidence'
 if path.exists() or evidence.exists():raise RuntimeError('Refusing to overwrite an existing regression record')
 start=time.monotonic();watch=MemoryWatch(HERE/'memory.jsonl',lambda:f'{a.sample} {a.mode}');watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch
 try:
  preview=w.drop.Preview(node,cylinder_id=state['current_identity']);fixtures=[o for o in preview.live.world.collision_objects if o.id.startswith('sorting_bin_')]
  forced_original=[None]
  if a.force_first_carry_rejection:
   evaluate=preview.evaluate;first=[True]
   def exercise_fallback(*args,**kwargs):
    planned,details=evaluate(*args,**kwargs)
    if first[0]:
     first[0]=False;forced_original[0]=bool(planned['full_preview']);planned=dict(planned,full_preview=False,reason='injected planning-only test rejection after actual carry validation')
    return planned,details
   preview.evaluate=exercise_fallback
  specs=w.objects(w.load(),pick.x,pick.y,pick.color);destination=next(x for x in specs if x.floor_z_m is not None and x.color==pick.color)
  w.planning_diagnostics.install(w.c,HERE/f'{stem}.collisions.jsonl',w.drop)
  def mib(key):
   return next(int(l.split()[1])/1024 for l in Path('/proc/'+('meminfo' if key=='MemAvailable' else 'self/status')).read_text().splitlines() if l.startswith(key+':'))
  result={'sample':a.sample,'mode':a.mode,'xy':[pick.x,pick.y],'color':pick.color,'forced_first_carry_rejection':a.force_first_carry_rejection,'memory_before_mib':mib('MemAvailable'),'rss_before_mib':mib('VmRSS')}
  try:
   pickup,planned,selection=candidate_planner.choose(preview,pick.x,pick.y,fixtures,destination,w.c,w.p,mode=a.mode,evidence_dir=evidence,check=watch.check)
   q=pickup[4]['arm'];margins=[float(min(q[i]-preview.kin.low[i],preview.kin.high[i]-q[i])) for i in range(len(q))]
   result.update(success=True,selection=selection,ik=q.tolist(),axis=pickup[4]['axis'].tolist(),yaw_rad=float(pickup[4]['angle']),carry=planned['full_preview'],phases={'approach':True,'descent':True,'closure':True,'first_lift':True,'extra_lift':True,'carry':True},joint_limit_margin_rad=margins,joint2_pickup_cap_margin_rad=math.radians(41.96)-float(q[1]),clearance_mm=pickup[3].get('minimum_transit_descent_clearance_mm'))
  except candidate_planner.PlanningExhausted as e:result.update(success=False,reason=str(e),selection={'mode':a.mode,'examined':len(list(evidence.glob('fast_*.grasp.json')))+len(list(evidence.glob('candidate_*.grasp.json')))})
  result['forced_original_carry_valid']=forced_original[0];result['wall_s']=time.monotonic()-start;result['memory_after_mib']=mib('MemAvailable');result['rss_after_mib']=mib('VmRSS')
  tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');os.replace(tmp,path);print(json.dumps(result),flush=True)
 finally:node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
