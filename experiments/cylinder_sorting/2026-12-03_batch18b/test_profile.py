"""Ensure the provisional selector only changes the five arm effort tags."""
import sys
from pathlib import Path
from xml.etree import ElementTree as ET
ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'src/robot_arm_control'))
from robot_arm_control.mass_profile import apply as mass
from robot_arm_control.actuator_profile import apply, LIMITS
for name in ('robot_fourbar_moveit.urdf','robot_fourbar_moveit_gazebo.urdf'):
 source=(ROOT/'src/six_dof_robot_description/urdf'/name).read_text(); original=ET.fromstring(mass(source,'realistic')); updated=ET.fromstring(apply(mass(source,'realistic'),'provisional'))
 for joint,value in LIMITS.items():
  a=original.find("joint[@name='%s']/limit"%joint); b=updated.find("joint[@name='%s']/limit"%joint)
  assert float(b.get('effort'))==value
  b.set('effort',a.get('effort'))
  hw=updated.find("ros2_control/joint[@name='%s']"%joint)
  if hw is not None:
   effort_state=hw.find("state_interface[@name='effort']"); assert effort_state is not None; hw.remove(effort_state)
 assert ET.tostring(original)==ET.tostring(updated), name
 assert apply(source,'baseline')==source
print('effort limits and arm effort state interfaces only: PASS')
from unittest.mock import patch
from types import SimpleNamespace as S
import tempfile
from robot_arm_control import held_cube_lift as held
urdf=(ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf').read_text()
srdf=(ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf').read_text()
xml=apply(mass(urdf,'realistic'),'provisional')
def call(*args): return S(values=[S(string_value=xml), S(string_value=srdf)])
def factory(path, semantic):
 assert ET.canonicalize(from_file=path,strip_text=True)==ET.canonicalize(xml,strip_text=True)
 return object()
with tempfile.TemporaryDirectory() as tmp, patch.object(held.tempfile,'gettempdir',return_value=tmp),patch.object(held,'RobotModel',side_effect=factory),patch.object(held,'Kinematics',side_effect=lambda root,state:state):
 cache={};first,_=held.load_models(call,'a',cache);second,_=held.load_models(call,'b',cache);assert first is second
print('provisional planning-model recognition and cache: PASS')
