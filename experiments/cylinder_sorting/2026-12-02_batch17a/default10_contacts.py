"""Pair saved sample 10 rejection states with preceding candidate scene snapshots."""
import json,os,subprocess
from pathlib import Path
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import PlanningScene
HERE=Path(__file__).parent;ROOT=HERE.resolve().parents[2];urdf=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';srdf=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
scenes=sorted(HERE.glob('default_10_candidate_*.scene.cdr'),key=lambda x:x.stat().st_mtime_ns)
with (HERE/'default10_contacts.jsonl').open('w') as out:
 for line in (HERE/'default_10.planning.jsonl').read_text().splitlines():
  e=json.loads(line);eligible=[f for f in scenes if f.stat().st_mtime<=e['wall_unix_s']]
  if not eligible:raise RuntimeError('No preceding candidate scene')
  f=eligible[-1];scene=deserialize_message(f.read_bytes(),PlanningScene);scene.robot_state.joint_state.name=e['joint_names'];scene.robot_state.joint_state.position=e['joint_positions'];scene.robot_state.joint_state.velocity=[];scene.robot_state.joint_state.effort=[]
  dst=HERE/f"invalid_default10_{len(eligible):02}_{e['check_index']:05}.cdr";dst.write_bytes(serialize_message(scene))
  available=next(int(l.split()[1])/1024 for l in Path('/proc/meminfo').read_text().splitlines() if l.startswith('MemAvailable:'))
  if available<1024:raise RuntimeError('memory below 1 GiB')
  r=subprocess.run(['/tmp/batch17a-contact-build/private_contact_report',str(urdf),str(srdf),str(dst)],capture_output=True,text=True,timeout=20)
  row={'source_scene':f.name,'invalid_scene':dst.name,'joint_names':e['joint_names'],'joint_positions':e['joint_positions'],'check_index':e['check_index'],'memory_before_mib':available,'exit':r.returncode,'missing_mesh':'Failed to open file' in r.stderr,'contacts':[x for x in r.stdout.splitlines() if x.startswith(('collision ','contact '))]}
  out.write(json.dumps(row)+'\n');out.flush();os.fsync(out.fileno())
print('default sample 10 contacts captured')
