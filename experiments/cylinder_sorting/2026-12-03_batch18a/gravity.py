"""Static gravity estimates from recorded joint configurations; no ROS or motion."""
import json,sys,tarfile,io
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as S
from xml.etree import ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'src/robot_arm_control'))
from robot_arm_control.mass_profile import apply,CONFIG
from robot_arm_control.validate_local_grasps import Kinematics,origin,vector
u=(ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf').read_text();config=json.loads(CONFIG.read_text());pilot=ROOT/'experiments/cylinder_sorting/2026-12-03_batch17e'
trials={n:json.loads((pilot/f'trial_{n:02}.json').read_text()) for n in (1,2,3)}
def stage(trial,name):return next(s['endpoint_target_rad'] for s in trials[trial]['stages'] if s['stage']==name)
green=trials[2];closed=stage(2,'closure');gnames=['gripper_joint_1','gripper_joint_2','gripper_joint_3','gripper_joint_4','gripper_guide_left_joint','gripper_guide_right_joint']
configs={'saved_start':[.1,.06,-.06,0.,.001], 'pre_grasp':stage(2,'free-space pregrasp'),'pickup_endpoint':stage(2,'40 mm pickup descent'),'first_lift':stage(2,'initial 5 mm lift'),'full_lift':stage(2,'extra 20 mm lift'),'release_blue':stage(1,'free-space carry'),'release_green':stage(2,'free-space carry'),'release_red':stage(3,'free-space carry')}
with tarfile.open(pilot/'pilot_evidence.tar.gz','r:gz') as tar:
 f=tar.extractfile('trial_02.trace.jsonl');carry=[x for line in f if (x:=json.loads(line)).get('event')=='controller_feedback' and x.get('stage')=='free-space carry' and len(x.get('actual_rad',[]))==5]
 if carry:configs['carry_mid_green']=carry[len(carry)//2]['actual_rad']
def evaluate(xml,q,payload):
 root=ET.fromstring(xml);jointmap={j.find('child').get('link'):j for j in root.findall('joint')};values={j.get('name'):0. for j in root.findall('joint') if j.get('type')!='fixed'};values.update(zip([f'joint_{i}' for i in range(1,6)],q));values.update(zip(gnames,closed));state=S(joint_state=S(name=list(values),position=list(values.values())));kin=Kinematics(root,state);tf=kin.transforms(values);torque=np.zeros(5);g=np.array([0.,0.,-9.81]);masses=[]
 for link in root.findall('link'):
  i=link.find('inertial')
  if i is None:continue
  xyz=np.array([float(x) for x in i.find('origin').get('xyz').split()]);t=tf[link.get('name')];com=t[:3,:3]@xyz+t[:3,3];masses.append((link.get('name'),float(i.find('mass').get('value')),com))
 if payload:masses.append(('grasp_contact',.020,tf['grasp_contact'][:3,3]))
 for j in range(1,6):
  joint=root.find(f"joint[@name='joint_{j}']");jt=tf[joint.find('parent').get('link')]@origin(joint.find('origin'));axis=jt[:3,:3]@vector(joint.find('axis').get('xyz'));point=jt[:3,3]
  for name,m,com in masses:
   child=name
   while child in jointmap:
    rel=jointmap[child]
    if rel.get('name')==f'joint_{j}':torque[j-1]-=float(axis@np.cross(com-point,m*g));break
    child=rel.find('parent').get('link')
 return torque.tolist()
def potential(xml,q,payload):
 root=ET.fromstring(xml);values={j.get('name'):0. for j in root.findall('joint') if j.get('type')!='fixed'};values.update(zip([f'joint_{i}' for i in range(1,6)],q));values.update(zip(gnames,closed));state=S(joint_state=S(name=list(values),position=list(values.values())));tf=Kinematics(root,state).transforms(values);energy=0.
 for link in root.findall('link'):
  i=link.find('inertial')
  if i is None:continue
  xyz=np.array([float(x) for x in i.find('origin').get('xyz').split()]);t=tf[link.get('name')];energy+=float(i.find('mass').get('value'))*9.81*(t[:3,:3]@xyz+t[:3,3])[2]
 if payload:energy+=.020*9.81*tf['grasp_contact'][2,3]
 return energy
results={}
for name,q in configs.items():
 row={'q_rad':q,'baseline_loaded_nm':evaluate(u,q,True),'baseline_unloaded_nm':evaluate(u,q,False)}
 for label,fraction in [('low',.30),('nominal',.45),('high',.65)]:
  c=deepcopy(config);c['effective_solid_fraction_assumed']=fraction;row[f'realistic_{label}_loaded_nm']=evaluate(apply(u,'realistic',c),q,True)
 results[name]=row
for xml in (u,apply(u,'realistic')):
 for q in configs.values():
  q=np.asarray(q);eps=1e-6;gradient=np.array([(potential(xml,q+np.eye(5)[j]*eps,True)-potential(xml,q-np.eye(5)[j]*eps,True))/(2*eps) for j in range(5)])
  assert np.max(np.abs(gradient-evaluate(xml,q,True)))<1e-6,'Static torque disagrees with potential-energy gradient'
out={'method':'Static gravity; servo parent links per user, nominal 20 g cylinder COM at grasp_contact. All configurations use hypothetical held cylinder even prior to grasp; unloaded values are also recorded. Orientation and exact payload offset unverified. Printing fraction range 0.30–0.65 is illustrative, not a confidence interval. Analytic torque checked against central finite differences of gravitational potential to 1e-6 N m.','results':results}
(HERE/'gravity.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps({k:{'baseline_j2_j4':[v['baseline_loaded_nm'][1],v['baseline_loaded_nm'][3]],'realistic_j2_j4':[v['realistic_nominal_loaded_nm'][1],v['realistic_nominal_loaded_nm'][3]]} for k,v in results.items()},indent=2))
