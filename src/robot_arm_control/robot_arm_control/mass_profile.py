"""Generate provisional mass-only URDF variant from the preserved baseline."""
import json, math, os
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
CONFIG=ROOT/'six_dof_robot_description/config/provisional_mass.json'

def profile():
 value=os.environ.get('ROBOT_MASS_PROFILE','baseline')
 if value not in ('baseline','realistic'):raise ValueError('Unknown robot mass profile: '+value)
 return value

def box_inertia(mass,dim):
 x,y,z=dim;return np.diag([mass*(y*y+z*z)/12,mass*(x*x+z*z)/12,mass*(x*x+y*y)/12])
def shift(mass,delta):
 d=np.asarray(delta);return mass*(np.dot(d,d)*np.eye(3)-np.outer(d,d))
def apply(xml,mode=None,config_override=None):
 mode=mode or profile()
 if mode=='baseline':return xml
 if mode!='realistic':raise ValueError('Unknown robot mass profile')
 config=config_override if config_override is not None else json.loads(CONFIG.read_text());root=ET.fromstring(xml);joints={j.get('name'):j for j in root.findall('joint')};servos={}
 for name,s in config['joint_servos'].items():
  joint=joints[name];parent=joint.find('parent').get('link');pos=[float(x) for x in joint.find('origin').get('xyz').split()]
  servos.setdefault(parent,[]).append((s['mass_kg'],pos,box_inertia(s['mass_kg'],s['box_m'])))
 scale=config['pla_density_kg_m3_assumed']*config['effective_solid_fraction_assumed']/config['cad_density_kg_m3_assumed']
 for link in root.findall('link'):
  inert=link.find('inertial')
  if inert is None:continue
  name=link.get('name');mass=inert.find('mass');old=float(mass.get('value'));origin=inert.find('origin');center=np.array([float(x) for x in origin.get('xyz','0 0 0').split()]);rpy=[float(x) for x in origin.get('rpy','0 0 0').split()]
  if any(abs(v)>1e-12 for v in rpy):raise ValueError('Nonzero inertial RPY requires explicit tensor rotation')
  elem=inert.find('inertia');v=lambda k:float(elem.get(k));tensor=np.array([[v('ixx'),v('ixy'),v('ixz')],[v('ixy'),v('iyy'),v('iyz')],[v('ixz'),v('iyz'),v('izz')]])
  if name=='gripper_servo_fixed':
   printed=config['nominal_gripper_servo_kg'];parts=[(printed,center,tensor*(printed/old))]
  else:
   printed=config['measured_printed_mass_kg'].get(name,old*scale);parts=[(printed,center,tensor*(printed/old))]
   if name in config['ancillary_mass_kg']:
    ancillary=config['ancillary_mass_kg'][name];parts.append((ancillary,center,box_inertia(ancillary,[.01,.01,.01])))
  parts+=servos.get(name,[]);total=sum(p[0] for p in parts);com=sum(m*np.asarray(c) for m,c,_ in parts)/total
  inertia=sum((i+shift(m,np.asarray(c)-com) for m,c,i in parts),np.zeros((3,3)))
  eig=np.linalg.eigvalsh(inertia)
  if total<=0 or eig[0]<=0 or eig[0]+eig[1]<eig[2]-1e-12:raise ValueError('Physically inadmissible inertia for '+name)
  mass.set('value',format(total,'.15g'));origin.set('xyz',' '.join(format(x,'.15g') for x in com))
  for key,value in zip(('ixx','ixy','ixz','iyy','iyz','izz'),(inertia[0,0],inertia[0,1],inertia[0,2],inertia[1,1],inertia[1,2],inertia[2,2])):elem.set(key,format(value,'.15g'))
 return ET.tostring(root,encoding='unicode')
