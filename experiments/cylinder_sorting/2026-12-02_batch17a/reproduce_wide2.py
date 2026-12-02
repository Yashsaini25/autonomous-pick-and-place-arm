"""Bounded planning-only reproduction in private scenes; never sends execution goals."""
import argparse,json,math,os,sys,time
from copy import deepcopy
from pathlib import Path
import numpy as np
import rclpy
from rclpy.serialization import serialize_message
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import one_cycle as w
from memory_watch import MemoryWatch

def memory_mib():
 w.available_memory()
 return next(int(line.split()[1])/1024 for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:'))

def main():
 ap=argparse.ArgumentParser();ap.add_argument('sample',type=int);ap.add_argument('--bins',action='store_true');args=ap.parse_args()
 out=HERE/f'wide2_reproduce_{args.sample:02}_{"bins" if args.bins else "no_bins"}.jsonl'
 progress=json.loads((ROOT/'experiments/cylinder_sorting/2026-12-01_batch16/progress.json').read_text());identity=progress['current_identity']
 sampler=w.SortingSampler(w.load()['baskets'])
 for _ in range(args.sample):pick=sampler.draw()
 watch=MemoryWatch(HERE/'planning_memory.jsonl',lambda:f'planning sample {args.sample}');watch.start()
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch
 try:
  preview=w.drop.Preview(node,cylinder_id=identity);live=preview.live
  fixtures=[o for o in live.world.collision_objects if args.bins and o.id.startswith('sorting_bin_')]
  target=w.c.cylinder(pick.x,pick.y);target.id=identity
  scene=w.c.scene_with(live,preview.table,target,*fixtures,omit=preview.replaced);scene.robot_state=preview.initial;scene.is_diff=False
  (HERE/f'wide2_planning_{args.sample:02}_{"bins" if args.bins else "no_bins"}.cdr').write_bytes(serialize_message(scene))
  removed={o.id for o in live.world.collision_objects if o.id.startswith('sorting_bin_')} if not args.bins else set()
  node.private_world=[w.c.CollisionObject(id=n,operation=w.c.CollisionObject.REMOVE) for n in sorted(removed)]+[deepcopy(o) for o in (preview.table,target,*fixtures)]
  center=np.array([pick.x,pick.y,.05]);natural=math.atan2(pick.y,pick.x)-math.radians(65);cap=math.radians(41.96)
  wide_meta={}
  def wide_candidates():
   original=preview.kin.high[1];preview.kin.high[1]=cap
   try:
    seeds=[preview.seed,preview.geometry.current,np.zeros_like(preview.geometry.current)]
    for j,delta in ((0,.3),(0,-.3),(2,.3),(2,-.3)):
     seed=preview.seed.copy();seed[j]=np.clip(seed[j]+delta,preview.kin.low[j],preview.kin.high[j]);seeds.append(seed)
    for offset in (0,10,-10,20,-20,25,-25,35,-35,45,-45,60,-60):
     angle=natural+math.radians(offset);axis=np.array([math.cos(angle),math.sin(angle),0.])
     for index,seed in enumerate(seeds):
      watch.check();q=preview.kin.solve(center,None,seed,75,closing_axis=axis);actual,_,_,_,closing,_=preview.kin.fk(q,True)
      error=float(np.linalg.norm(actual-center));alignment=bool(closing@axis>=math.cos(math.radians(1.)))
      wide_meta.update(offset_deg=offset,seed_index=index,seed_rad=seed.tolist())
      yield error,alignment,angle,axis,q
   finally:preview.kin.high[1]=original
  candidates=wide_candidates();count=0;prior=[]
  with out.open('w') as stream:
   for candidate in candidates:
    watch.check()
    if not candidate[1] or candidate[0]>.00015:continue
    try:balance=preview.geometry.balance(center,candidate,cap)
    except ValueError:continue
    q=balance['arm'];
    if any(max(abs(q-x))<.02 for x in prior):continue
    prior.append(q.copy());count+=1;start=time.monotonic()
    event={'sample':args.sample,'bins':args.bins,'candidate':count,'xyz':[pick.x,pick.y,.05],'axis':balance['axis'].tolist(),'angle_rad':float(balance['angle']),'ik_rad':q.tolist(),'memory_before_mib':memory_mib(),'search':dict(wide_meta)}
    def log(e):stream.write(json.dumps(e,allow_nan=False)+'\n');stream.flush();os.fsync(stream.fileno())
    log({'event':'candidate_started',**event})
    original=w.p.replay;replay_count=[0]
    def capture(path,inspect,*rest):
     replay_count[0]+=1
     name=f'wide2_trajectory_{args.sample:02}_{"bins" if args.bins else "no_bins"}_{count:02}_{replay_count[0]:02}.cdr'
     (HERE/name).write_bytes(serialize_message(path))
     return original(path,inspect,*rest)
    w.p.replay=capture
    try:
     result=w.c.task_pick(node,scene,preview.model,preview.geometry,target,balance)
     event.update(valid=True,clearance_mm=result.get('minimum_transit_descent_clearance_mm'),trajectories=replay_count[0])
    except w.c.Rejected as exc:event.update(valid=False,reason=str(exc),trajectories=replay_count[0])
    finally:w.p.replay=original
    event['duration_s']=time.monotonic()-start;event['memory_after_mib']=memory_mib();log({'event':'candidate_finished',**event})
    if count>=10:break
  print('sample',args.sample,'bins',args.bins,'candidates',count,flush=True)
 finally:node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
