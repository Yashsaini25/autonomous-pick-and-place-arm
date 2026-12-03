"""Mass-profile validation without changing the running simulation."""
import sys, tempfile
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
from xml.etree import ElementTree as ET
ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'src/robot_arm_control'))
from robot_arm_control.mass_profile import apply
from robot_arm_control import held_cube_lift as h
u=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';s=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf';xml=apply(u.read_text(),'realistic');cache={};made=[]
def call(*args):return S(values=[S(string_value=xml),S(string_value=s.read_text())])
def factory(path,semantic):
 assert ET.canonicalize(from_file=path,strip_text=True)==ET.canonicalize(xml,strip_text=True)
 result=object();made.append(result);return result
with tempfile.TemporaryDirectory() as tmp,patch.object(h.tempfile,'gettempdir',return_value=tmp),patch.object(h,'RobotModel',side_effect=factory),patch.object(h,'Kinematics',side_effect=lambda root,state:state):
 a,ka=h.load_models(call,'fresh-a',model_cache=cache);b,kb=h.load_models(call,'fresh-b',model_cache=cache)
 assert a is b and ka=='fresh-a' and kb=='fresh-b' and len(made)==1
print('realistic active-description recognition, generated model and cache: PASS')
