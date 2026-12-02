"""Report contacts for captured descent rejections in saved private scenes.

Closure/lift scenes have extra ACM or attachment mutations and are deliberately
not reconstructed by this tool; they require an exact stage-specific snapshot.
"""
import json,os,subprocess,time
from pathlib import Path
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import PlanningScene
HERE=Path(__file__).parent;ROOT=HERE.resolve().parents[2];URDF=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';SRDF=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf';BINARY=Path('/tmp/batch17a-contact-build/private_contact_report')
if not BINARY.exists():raise RuntimeError('Build Batch 17A C++ contact_tool first')
def available():
 m=next(int(x.split()[1])/1024 for x in Path('/proc/meminfo').read_text().splitlines() if x.startswith('MemAvailable:'))
 if m<1024:raise RuntimeError('Available memory below 1 GiB; mandatory stop')
 if m<1536:print(f'Warning: available memory below 1.5 GiB ({m:.0f} MiB)',flush=True)
 return m
with (HERE/'contacts.jsonl').open('w') as out:
 for collisions in sorted(HERE.glob('[0-9][0-9]_*.collisions.jsonl')):
  stem=collisions.name.removesuffix('.collisions.jsonl');directory=HERE/f'{stem}_evidence';log=directory/'rejections.jsonl'
  if not log.exists():continue
  reasons={}
  for line in log.read_text().splitlines():
   e=json.loads(line);key=e['candidate'];key=f'candidate_{key:02}' if isinstance(key,int) else key;reasons[key]=e['reason']
  scenes=sorted(directory.glob('*.scene.cdr'),key=lambda f:f.stat().st_mtime_ns)
  for i,line in enumerate(collisions.read_text().splitlines()):
   event=json.loads(line);prior=[x for x in scenes if x.stat().st_mtime<=event['wall_unix_s']]
   if not prior:continue
   scene_file=prior[-1];candidate=scene_file.name.removesuffix('.scene.cdr');reason=reasons.get(candidate,'')
   exact=Path(event['exact_scene']) if event.get('exact_scene') else None
   if exact and exact.exists():snapshot=exact
   else:
    if '40 mm descent:' not in reason:continue
    scene=deserialize_message(scene_file.read_bytes(),PlanningScene);scene.robot_state.joint_state.name=event['joint_names'];scene.robot_state.joint_state.position=event['joint_positions'];scene.robot_state.joint_state.velocity=[];scene.robot_state.joint_state.effort=[]
    snapshot=directory/f'{candidate}.invalid_{i:04}.cdr';snapshot.write_bytes(serialize_message(scene))
   before=available()
   run=subprocess.run([str(BINARY),str(URDF),str(SRDF),str(snapshot)],capture_output=True,text=True,timeout=20)
   row={'case':stem,'candidate':candidate,'reason':reason,'check_index':event['check_index'],'scene':str(snapshot),'memory_before_mib':before,'memory_after_mib':available(),'exit':run.returncode,'missing_mesh':'Failed to open file' in run.stderr,'contacts':[x for x in run.stdout.splitlines() if x.startswith(('collision ','contact '))]}
   out.write(json.dumps(row)+'\n');out.flush();os.fsync(out.fileno())
print('Saved descent collision contacts')
