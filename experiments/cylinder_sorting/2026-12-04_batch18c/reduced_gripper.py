"""Offline virtual-work single-input four-bar model; not a Gazebo actuator.

One hypothetical right gear actuator q1=-theta drives the 1:1 counter-rotating
left gear and the four kinematically solved four-bar coordinates.  It supplies
one bounded generalized torque, not one independent motor per joint.  This
model does not model compliance, contact dynamics, backlash or joint friction.
"""
import importlib.util,math,sys
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src/robot_arm_control'))
from robot_arm_control.validate_local_grasps import Kinematics,origin,vector
spec=importlib.util.spec_from_file_location('fourbar',ROOT/'src/six_dof_robot_description/scripts/gripper_fourbar.py');fourbar=importlib.util.module_from_spec(spec);spec.loader.exec_module(fourbar)
JOINTS=('gripper_joint_1','gripper_joint_2','gripper_joint_3','gripper_joint_4','gripper_guide_left_joint','gripper_guide_right_joint')
class ReducedGripper:
 def __init__(self):
  self.model=ET.parse(ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf').getroot()
  names=[j.get('name') for j in self.model.findall('joint') if j.get('type')!='fixed']
  state=SimpleNamespace(joint_state=SimpleNamespace(name=names,position=[0.]*len(names)))
  self.kin=Kinematics(self.model,state);self.base=dict(zip(names,[0.]*len(names)))
  self.pads=[]
  for name in ('finger_1','finger_2'):
   c=self.model.find("link[@name='%s']/collision"%name)
   self.pads.append((name,origin(c.find('origin')),vector(c.find('geometry/box').get('size'))/2))
 def coordinates(self,theta):
  if not math.isfinite(theta) or not 0<=theta<=fourbar.CLOSURE_MAX:raise ValueError('closure angle outside model range')
  d=fourbar.joint_positions(1-theta/fourbar.CLOSURE_MAX)
  return np.array([d[n] for n in JOINTS])
 def inner_faces(self,theta,arm=None,axis=None):
  values=self.base|dict(zip(JOINTS,self.coordinates(theta),strict=True))
  if arm is not None:values.update(dict(zip(self.kin.names,arm,strict=True)))
  tf=self.kin.transforms(values)
  boxes=[(tf[n]@frame,half) for n,frame,half in self.pads];centers=[t[:3,3] for t,_ in boxes]
  axis=centers[1]-centers[0] if axis is None else np.asarray(axis,dtype=float);axis=axis/np.linalg.norm(axis)
  edges=[]
  for t,half in boxes:
   c=float(t[:3,3]@axis);extent=float(abs(t[:3,:3].T@axis)@half);edges.append((c-extent,c+extent))
  edges.sort();return np.array([edges[0][1],edges[1][0]])
 def gap(self,theta,arm=None,axis=None):
  edges=self.inner_faces(theta,arm,axis);return float(edges[1]-edges[0])
 def jacobian(self,theta,step=1e-5,arm=None,axis=None):
  lo=max(0.,theta-step);hi=min(fourbar.CLOSURE_MAX,theta+step)
  if hi<=lo:raise ValueError('invalid finite-difference interval')
  return (self.coordinates(hi)-self.coordinates(lo))/(hi-lo),(self.gap(hi,arm,axis)-self.gap(lo,arm,axis))/(hi-lo)
 def virtual_load(self,theta,joint_torques):
  jac,_=self.jacobian(theta);return float(jac@np.asarray(joint_torques,dtype=float))
 def force_ideal(self,theta,servo_limit=.17,arm=None,axis=None):
  _,dg=self.jacobian(theta,arm=arm,axis=axis)
  if abs(dg)<1e-8:raise ValueError('gap Jacobian is singular')
  return servo_limit/abs(dg)

class ScalarServo:
 """Bounded illustrative one-DOF dynamics; no Gazebo integration."""
 def __init__(self,model,inertia=.002,kp=.8,kd=.08,limit=.17):
  if not (inertia>0 and kp>=0 and kd>=0 and limit>0):raise ValueError('Invalid servo parameters')
  self.model=model;self.inertia=inertia;self.kp=kp;self.kd=kd;self.limit=limit
 def step(self,theta,velocity,target,joint_loads,dt):
  if not (0<dt<=.01 and all(map(math.isfinite,[theta,velocity,target]))):raise ValueError('Invalid integration input')
  torque=max(-self.limit,min(self.limit,self.kp*(target-theta)-self.kd*velocity))
  generalized_load=self.model.virtual_load(theta,joint_loads)
  acceleration=(torque+generalized_load)/self.inertia
  next_velocity=velocity+acceleration*dt;next_theta=theta+next_velocity*dt
  if next_theta<0:next_theta=0.;next_velocity=max(0.,next_velocity)
  if next_theta>fourbar.CLOSURE_MAX:next_theta=fourbar.CLOSURE_MAX;next_velocity=min(0.,next_velocity)
  return {'theta':next_theta,'velocity':next_velocity,'servo_torque_nm':torque,'generalized_load_nm':generalized_load}

def contact_step(servo,theta,velocity,target,diameter,stiffness,dt,*,arm=None,axis=None):
 """Illustrative rigid symmetric one-DOF contact with compliant pads.

 stiffness is per-finger N/m and explicitly hypothetical.  No friction,
 cylinder dynamics, load sharing or physical force is measured here.
 """
 if diameter<=0 or stiffness<0:raise ValueError('Invalid contact parameters')
 gap=servo.model.gap(theta,arm,axis);penetration=max(0.,diameter-gap)
 normal=stiffness*penetration/2
 _,dg=servo.model.jacobian(theta,arm=arm,axis=axis)
 torque=max(-servo.limit,min(servo.limit,servo.kp*(target-theta)-servo.kd*velocity))
 # Virtual work: the two symmetric contacts perform N * dg against closure.
 reaction=normal*dg
 acceleration=(torque+reaction)/servo.inertia
 v=velocity+acceleration*dt;q=theta+v*dt
 q=max(0.,min(fourbar.CLOSURE_MAX,q))
 return {'theta':q,'velocity':v,'servo_torque_nm':torque,'modeled_normal_n':normal,'contact_reaction_nm':reaction,'gap_m':gap}
