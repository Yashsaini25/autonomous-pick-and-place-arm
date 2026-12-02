"""Compare Python production local_scene collision booleans with C++ on same snapshots."""
import json,subprocess,sys,time
from pathlib import Path
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import PlanningScene
from moveit.core.robot_model import RobotModel
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import one_cycle as w
urdf=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';srdf=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
model=RobotModel(str(urdf),str(srdf));rows=[]
for file in [HERE/'control_valid.cdr',HERE/'control_invalid.cdr',HERE/'state_10_00_bins.cdr',HERE/'state_10_00_no_bins.cdr']:
 w.available_memory();scene=deserialize_message(file.read_bytes(),PlanningScene);local=w.p.local_scene(scene,model)
 try: w.c.Check(local)(scene.robot_state); valid=True
 except w.c.Rejected: valid=False
 result=subprocess.run(['/tmp/batch17a-contact-build/private_contact_report',str(urdf),str(srdf),str(file)],capture_output=True,text=True,timeout=20)
 c=next((x for x in result.stdout.splitlines() if x.startswith('collision ')),None)
 rows.append({'file':file.name,'python_valid':valid,'cpp':c,'cpp_exit':result.returncode,'missing_mesh':'Failed to open file' in result.stderr})
(HERE/'validator_comparison.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(rows,indent=2))
