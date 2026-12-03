"""Generate full inertial audit and validate mass-only equivalence."""
import json,sys,math
from copy import deepcopy
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'src/robot_arm_control'))
from robot_arm_control.mass_profile import apply,CONFIG
files=[ROOT/'src/six_dof_robot_description/urdf'/n for n in ('robot_fourbar_moveit.urdf','robot_fourbar_moveit_gazebo.urdf')]
def report(root):
 out={}
 for link in root.findall('link'):
  item=link.find('inertial')
  if item is None:out[link.get('name')]=None;continue
  a=item.find('inertia').attrib;v=lambda k:float(a[k]);I=np.array([[v('ixx'),v('ixy'),v('ixz')],[v('ixy'),v('iyy'),v('iyz')],[v('ixz'),v('iyz'),v('izz')]]);eig=np.linalg.eigvalsh(I);mass=float(item.find('mass').get('value'))
  assert mass>0 and eig[0]>0 and eig[0]+eig[1]>=eig[2]-1e-12
  out[link.get('name')]={'mass_kg':mass,'com_m':[float(x) for x in item.find('origin').get('xyz').split()],'inertia_kg_m2':I.tolist(),'principal_moments':eig.tolist()}
 return out
def strip(root):
 x=deepcopy(root)
 for link in x.findall('link'):
  for i in link.findall('inertial'):link.remove(i)
 return ET.canonicalize(ET.tostring(x,encoding='unicode'),strip_text=True)
result={'config':json.loads(CONFIG.read_text()),'variants':{}}
for path in files:
 original=ET.fromstring(path.read_text());altered=ET.fromstring(apply(path.read_text(),'realistic'));assert strip(original)==strip(altered),'Geometry/joint/controller change detected'
 old=report(original);new=report(altered);assert old.keys()==new.keys();result['variants'][path.name]={'baseline':old,'realistic':new,'baseline_total_kg':sum(x['mass_kg'] for x in old.values() if x),'realistic_total_kg':sum(x['mass_kg'] for x in new.values() if x),'mass_only_equivalence':True}
a,b=result['variants'].values();assert a['baseline']==b['baseline'] and a['realistic']==b['realistic']
(HERE/'mass_audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
print('Mass-only geometry equivalence, Gazebo/MoveIt inertia agreement and positive principal moments: PASS')
print('Baseline kg',a['baseline_total_kg'],'realistic kg',a['realistic_total_kg'])
