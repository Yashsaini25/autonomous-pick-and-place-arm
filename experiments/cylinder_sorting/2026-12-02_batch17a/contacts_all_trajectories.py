"""Report C++ contacts for saved first invalid interpolation states."""
import json,subprocess,os
from pathlib import Path
HERE=Path(__file__).parent;ROOT=HERE.resolve().parents[2];urdf=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';srdf=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
def memory():return next(int(x.split()[1])/1024 for x in Path('/proc/meminfo').read_text().splitlines() if x.startswith('MemAvailable:'))
with (HERE/'all_trajectory_contacts.jsonl').open('w') as out:
 for line in (HERE/'all_trajectory_comparisons.jsonl').read_text().splitlines():
  r=json.loads(line)
  for mode,d in r['results'].items():
   if d['valid']:continue
   before=memory()
   if before<1024:raise RuntimeError('memory below 1 GiB')
   proc=subprocess.run(['/tmp/batch17a-contact-build/private_contact_report',str(urdf),str(srdf),str(HERE/d['invalid_scene'])],capture_output=True,text=True,timeout=20)
   e={'sample':r['sample'],'trajectory':r['trajectory'],'mode':mode,'check_index':d['check_index'],'scene':d['invalid_scene'],'memory_before_mib':before,'memory_after_mib':memory(),'status':proc.returncode,'output':[l for l in proc.stdout.splitlines() if l.startswith(('collision ','contact '))],'missing_mesh':'Failed to open file' in proc.stderr}
   out.write(json.dumps(e)+'\n');out.flush();os.fsync(out.fileno())
print('contacts recorded')
