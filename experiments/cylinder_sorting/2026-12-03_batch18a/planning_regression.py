"""Plan only against the generated realistic collision model; no motion."""
import gc,json,os,sys,tempfile,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy
from moveit.core.robot_model import RobotModel
import one_cycle as w
from memory_watch import MemoryWatch
from robot_arm_control.mass_profile import apply
source=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';srdf=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
watch=MemoryWatch(HERE/'planning_memory.jsonl',lambda:'offline realistic regression',rss_ceiling_mib=512);watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch
try:
 with tempfile.NamedTemporaryFile(mode='w',suffix='.urdf') as f:
  f.write(apply(source.read_text(),'realistic'));f.flush();real_model=RobotModel(f.name,str(srdf));sampler=w.SortingSampler(w.load()['baskets']);all_=[sampler.draw() for _ in range(16)]
  for n in (8,14,16):
   watch.check();pick=all_[n-1];start=time.monotonic();preview=w.drop.Preview(node,cylinder_id='batch18a_private_cylinder');preview.model=real_model
   fixtures=[x for x in preview.live.world.collision_objects if x.id.startswith('sorting_bin_')];destination=next(x for x in w.objects(w.load(),pick.x,pick.y,pick.color) if x.floor_z_m is not None and x.color==pick.color)
   record={'sample':n,'color':pick.color,'xy':[pick.x,pick.y],'mode':'private realistic model; live MoveGroup baseline geometry'}
   try:
    pickup,planned,selection=w.candidate_planner.choose(preview,pick.x,pick.y,fixtures,destination,w.c,w.p,mode='improved',check=watch.check,evidence_dir=HERE/f'planning_{n:02}_evidence');record.update(success=bool(planned['full_preview']),selection=selection,arm=pickup[4]['arm'].tolist())
   except w.candidate_planner.PlanningExhausted as error:record.update(success=False,error=str(error))
   record['wall_s']=time.monotonic()-start
   with (HERE/'planning_results.jsonl').open('a') as out:out.write(json.dumps(record)+'\n');out.flush();os.fsync(out.fileno())
   print(json.dumps(record),flush=True);del preview;gc.collect()
finally:node.destroy_node();rclpy.shutdown();watch.close()
