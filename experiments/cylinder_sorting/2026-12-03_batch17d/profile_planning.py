"""Bounded motion-free profile of production planning operations."""
import argparse,gc,json,os,sys,threading,time,tracemalloc
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy
import one_cycle as w
from memory_watch import MemoryWatch,processes,snapshot
from batch_runner import sustained_growth

ID='sorting_cylinder_20261129_020_fdf1e61427624ae0a46aad3c625be3c3'
def write(event):
 event['wall_unix_s']=time.time()
 with (HERE/'profile.jsonl').open('a') as f:f.write(json.dumps(event,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
def metrics():
 gc.collect();status={}
 for line in Path('/proc/self/status').read_text().splitlines():
  if line.startswith(('VmRSS:','Threads:')):
   k,v=line.split(':',1);status[k]=int(v.split()[0])
 roll={}
 try:
  for line in Path('/proc/self/smaps_rollup').read_text().splitlines():
   k,_,v=line.partition(':')
   if k in ('Pss','Private_Clean','Private_Dirty'):roll[k]=int(v.split()[0])
 except (OSError,ValueError):pass
 obj=gc.get_objects();counts={k:sum(type(x).__name__==k for x in obj) for k in ('Preview','RobotModel','PlanningScene','OneCycle','FeedbackMonitor','ActionClient','Future','Client','Subscription','RobotTrajectory','JointTrajectory','CollisionObject')}
 trace=tracemalloc.get_traced_memory() if tracemalloc.is_tracing() else None
 return {'rss_kib':status.get('VmRSS'),'threads':status.get('Threads'),'rollup_kib':roll,'fds':len(list(Path('/proc/self/fd').iterdir())),'python_threads':threading.active_count(),'gc_tracked':len(obj),'important_objects':counts,'python_trace_bytes':trace,'system':snapshot(),'children':[r for r in processes() if r['ppid']==os.getpid()]}
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--session',required=True);ap.add_argument('--iterations',type=int,default=4);ap.add_argument('--models-only',action='store_true');ap.add_argument('--reuse-model',action='store_true');ap.add_argument('--trace-python',action='store_true');ap.add_argument('--unwrapped',action='store_true');ap.add_argument('--samples',default='8');args=ap.parse_args()
 if not 1<=args.iterations<=5:raise ValueError('bounded iterations required')
 tracemalloc.start(1) if args.models_only or args.trace_python else None
 watch=MemoryWatch(HERE/f'{args.session}.memory.jsonl',lambda:args.session,rss_ceiling_mib=512);watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch
 elapsed_start=time.monotonic();rss=[]
 try:
  selected=[int(x) for x in args.samples.split(',')]
  retained_preview=w.drop.Preview(node,cylinder_id=ID) if args.reuse_model else None;first_model=None;last_scene=last_state=last_kin=None
  for index in range(1,args.iterations+1):
   sample_number=selected[(index-1)%len(selected)];sampler=w.SortingSampler(w.load()['baskets'])
   for _ in range(sample_number):pick=sampler.draw()
   watch.check();before=metrics();trace_before=tracemalloc.take_snapshot() if args.trace_python else None;start=time.monotonic();times={};originals=[]
   def wrap(obj,name,label):
    old=getattr(obj,name)
    def timed(*a,**kw):
     t=time.monotonic()
     try:return old(*a,**kw)
     finally:times[label]=times.get(label,0.)+time.monotonic()-t
    originals.append((obj,name,old));setattr(obj,name,timed)
   try:
    t=time.monotonic();preview=retained_preview if args.reuse_model else w.drop.Preview(node,cylinder_id=ID);times['model_and_scene']=time.monotonic()-t
    if first_model is None:first_model=preview.model
    model_reused=preview.model is first_model
    refreshed={'scene':last_scene is None or preview.live is not last_scene,'state':last_state is None or preview.initial is not last_state,'kinematics':last_kin is None or preview.kin is not last_kin}
    last_scene,last_state,last_kin=preview.live,preview.initial,preview.kin
    if not args.models_only:
     fixtures=[o for o in preview.live.world.collision_objects if o.id.startswith('sorting_bin_')]
     destination=next(o for o in w.objects(w.load(),pick.x,pick.y,pick.color) if o.floor_z_m is not None and o.color==pick.color)
     if not args.unwrapped:
      wrap(preview.kin,'solve','ik_solve_inclusive');wrap(w.p,'plan_descent','descent_inclusive');wrap(w.p,'plan_transit','transit_inclusive');wrap(w.p,'replay','interpolation_collision_inclusive');wrap(preview,'evaluate','carry_inclusive')
     pickup,plan,selection=w.candidate_planner.choose(preview,pick.x,pick.y,fixtures,destination,w.c,w.p,mode='improved',check=watch.check)
     if not plan['full_preview']:raise RuntimeError('Full planning validation did not pass')
     del pickup,plan,selection,fixtures,destination
   finally:
    for obj,name,old in reversed(originals):setattr(obj,name,old)
    originals.clear()
    if 'preview' in locals():del preview
    node.private_world=[];gc.collect()
   after=metrics();rss.append(after['rss_kib']/1024)
   top=[str(x) for x in tracemalloc.take_snapshot().compare_to(trace_before,'lineno')[:8]] if trace_before is not None else []
   event={'event':'completed','session':args.session,'iteration':index,'models_only':args.models_only,'sample':sample_number,'model_reused':model_reused,'refreshed':refreshed,'duration_s':time.monotonic()-start,'phase_times_inclusive_s':times,'before':before,'after_cleanup':after,'python_allocation_changes':top};write(event);print(json.dumps(event),flush=True)
   if sustained_growth(rss):write({'event':'growth_stop','session':args.session,'rss_mib':rss[-4:]});break
   if time.monotonic()-elapsed_start>1500:write({'event':'budget_stop','session':args.session});break
 finally:node.destroy_node();rclpy.shutdown();watch.close()
 write({'event':'process_cleanup','session':args.session,'metrics':metrics()})
if __name__=='__main__':
 try:main()
 except BaseException as e:write({'event':'error','error':repr(e)});raise
