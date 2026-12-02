"""Replay identical saved descent trajectories in equivalent private scenes."""
import json,sys,os,time
from pathlib import Path
from copy import deepcopy
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import PlanningScene
from trajectory_msgs.msg import JointTrajectory
from moveit.core.robot_model import RobotModel
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import one_cycle as w

def mem():
 w.available_memory();return next(int(l.split()[1])/1024 for l in Path('/proc/meminfo').read_text().splitlines() if l.startswith('MemAvailable:'))
urdf=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';srdf=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
model=RobotModel(str(urdf),str(srdf));_,jaw=w.p.load_pick_inputs();preclose=jaw(1.-.025/1.14)
with (HERE/'approach_comparisons.jsonl').open('w') as out:
 for sample in (8,10):
  for source in ('bins','no_bins'):
   basefile=HERE/f'planning_{sample:02}_{source}.cdr'
   if not basefile.exists():continue
   base=deserialize_message(basefile.read_bytes(),PlanningScene)
   log=HERE/f'reproduce_{sample:02}_{source}.jsonl'
   if not log.exists():continue
   events=[json.loads(line) for line in log.read_text().splitlines() if 'candidate_finished' in line]
   paths=[HERE/f"trajectory_{sample:02}_{source}_{e['candidate']:02}_{e['trajectories']:02}.cdr" for e in events if e.get('valid') and e['trajectories']]
   for path in paths:
    traj=deserialize_message(path.read_bytes(),JointTrajectory)
    if traj.joint_names!=w.p.ARM:continue
    traj=w.time_free_space(traj)
    row={'sample':sample,'trajectory':path.name,'source':source,'memory_before_mib':mem(),'results':{}}
    for mode in ('bins','no_bins'):
     scene=deepcopy(base)
     if mode=='no_bins':scene.world.collision_objects=[o for o in scene.world.collision_objects if not o.id.startswith('sorting_bin_')]
     elif source=='no_bins':
      withbins=deserialize_message((HERE/f'sample_{sample:02}_bins.cdr').read_bytes(),PlanningScene)
      scene.world.collision_objects.extend([o for o in withbins.world.collision_objects if o.id.startswith('sorting_bin_')])
     local=w.p.local_scene(scene,model);check=w.c.Check(local);idx=[0];bad=[None]
     def inspect(q):
      idx[0]+=1;state=w.p.state_at(scene.robot_state,q,preclose)
      try:check(state)
      except w.c.Rejected:
       bad[0]=state;raise
     try:w.p.replay(traj,inspect,.15,.60);result={'valid':True,'checks':idx[0],'minimum_clearance_mm':check.millimetres()}
     except w.c.Rejected:
      scene.robot_state=bad[0];filename=f'invalid_{path.stem}_{mode}.cdr';(HERE/filename).write_bytes(serialize_message(scene))
      result={'valid':False,'check_index':idx[0],'joint_names':bad[0].joint_state.name,'joint_positions':list(bad[0].joint_state.position),'invalid_scene':filename,'minimum_clearance_mm':check.millimetres()}
     row['results'][mode]=result
    row['memory_after_mib']=mem();out.write(json.dumps(row,allow_nan=False)+'\n');out.flush();os.fsync(out.fileno())
print('identical approach trajectory replay complete',flush=True)
