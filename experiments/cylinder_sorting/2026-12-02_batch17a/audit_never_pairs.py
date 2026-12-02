"""Private audit of SRDF Never pairs at sampled hypothetical IK states."""
import json,subprocess,os,sys
from pathlib import Path
from copy import deepcopy
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import PlanningScene
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import one_cycle as w
urdf=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';srdf=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
_,jaw=w.p.load_pick_inputs();pre=jaw(1.-.025/1.14)
with (HERE/'never_pair_audit.jsonl').open('w') as out:
 for f in sorted(HERE.glob('range?_reproduce_*_bins.jsonl')):
  for line in f.read_text().splitlines():
   e=json.loads(line)
   if e.get('event')!='candidate_finished':continue
   q=e['ik_rad']
   if abs(q[3])<=.7854 and -.3491<=q[1]<=.7854:continue
   w.available_memory();base=deserialize_message((HERE/f"range{e['variant']}_planning_{e['sample']:02}_bins.cdr").read_bytes(),PlanningScene);base.robot_state=w.p.state_at(base.robot_state,q,pre)
   file=HERE/f"never_{e['variant']}_{e['sample']:02}_{e['candidate']:02}.cdr";file.write_bytes(serialize_message(base))
   results={}
   for mode in ('production','audit-never'):
    cmd=['/tmp/batch17a-contact-build/private_contact_report',str(urdf),str(srdf),str(file)]
    if mode=='audit-never':cmd.append(mode)
    run=subprocess.run(cmd,capture_output=True,text=True,timeout=20);results[mode]={'exit':run.returncode,'output':[x for x in run.stdout.splitlines() if x.startswith(('collision ','contact '))]}
   out.write(json.dumps({'sample':e['sample'],'variant':e['variant'],'candidate':e['candidate'],'ik_rad':q,'results':results})+'\n');out.flush();os.fsync(out.fileno())
print('private Never-pair audit complete')
