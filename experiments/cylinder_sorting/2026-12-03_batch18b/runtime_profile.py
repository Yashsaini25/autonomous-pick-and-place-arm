"""Classify the active MoveIt robot description against approved generated models."""
from pathlib import Path
from xml.etree import ElementTree as ET
from rcl_interfaces.srv import GetParameters
from robot_arm_control.mass_profile import apply as mass
from robot_arm_control.actuator_profile import VELOCITIES, apply as actuator, apply_velocity
from gz.transport import Node as GazeboNode
from gz.msgs.empty_pb2 import Empty
from gz.msgs.serialized_map_pb2 import SerializedStepMap
from gz.msgs.axis_pb2 import Axis
NAME_COMPONENT=17448053894352336366
AXIS_COMPONENT=2137893832496196346
ROOT=Path(__file__).resolve().parents[3]
SOURCE=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf'
GAZEBO_SOURCE=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit_gazebo.urdf'

def classify(xml):
 original=SOURCE.read_text(); realistic=mass(original,'realistic')
 candidates={'baseline':original,'realistic_mass_only':realistic,'provisional_actuators':actuator(realistic,'provisional')}
 candidates.update({name:apply_velocity(candidates['provisional_actuators'],name)
                    for name in VELOCITIES if name!='reference'})
 active=ET.canonicalize(xml,strip_text=True)
 matches=[name for name,value in candidates.items() if ET.canonicalize(value,strip_text=True)==active]
 if len(matches)!=1:raise RuntimeError('Active MoveIt robot description does not match an approved model')
 return matches[0]

def read_profile(node):
 request=GetParameters.Request();request.names=['robot_description']
 response=node.call(GetParameters,'/move_group/get_parameters',request)
 if len(response.values)!=1 or not response.values[0].string_value:raise RuntimeError('Active robot description unavailable')
 xml=response.values[0].string_value
 profile=classify(xml);verify_gazebo(xml)
 node.performance_profile = profile if profile in VELOCITIES else 'reference'
 return 'provisional_actuators' if profile in VELOCITIES else profile


def verify_gazebo(xml,gz=None):
 """Require fresh unique Gazebo joint axes to agree with the active MoveIt model."""
 gz=gz or GazeboNode();ok,state=gz.request('/world/empty/state',Empty(),Empty,SerializedStepMap,4000)
 if not ok:raise RuntimeError('Gazebo runtime joint-axis readback unavailable')
 profile=classify(xml);planning=ET.fromstring(xml)
 gazebo_xml=GAZEBO_SOURCE.read_text()
 if profile!='baseline':gazebo_xml=mass(gazebo_xml,'realistic')
 calibrated = profile=='provisional_actuators' or profile in VELOCITIES
 if calibrated:gazebo_xml=actuator(gazebo_xml,'provisional')
 if profile in VELOCITIES:gazebo_xml=apply_velocity(gazebo_xml,profile)
 expected=ET.fromstring(gazebo_xml);found={}
 for entity in state.state.entities.values():
  name=entity.components.get(NAME_COMPONENT)
  if name is None:continue
  label=name.component.decode('utf8',errors='replace')
  if label not in ('joint_1','joint_2','joint_3','joint_4','joint_5'):continue
  if label in found:raise RuntimeError('Duplicate Gazebo arm joint name: '+label)
  component=entity.components.get(AXIS_COMPONENT)
  if component is None:raise RuntimeError('Missing Gazebo joint-axis component: '+label)
  axis=Axis();axis.ParseFromString(component.component)
  limit=expected.find("joint[@name='%s']/limit"%label)
  if limit is None:raise RuntimeError('MoveIt arm limit unavailable: '+label)
  values={'effort':axis.limit_effort,'velocity':axis.limit_velocity,'lower':axis.limit_lower,'upper':axis.limit_upper}
  for key,value in values.items():
   if abs(value-float(limit.get(key)))>1e-6:raise RuntimeError('Gazebo/MoveIt '+label+' '+key+' limit mismatch')
  planning_limit=planning.find("joint[@name='%s']/limit"%label)
  for key in ('velocity','lower','upper'):
   if abs(values[key]-float(planning_limit.get(key)))>1e-6:raise RuntimeError('Gazebo/MoveIt '+label+' '+key+' limit mismatch')
  if calibrated and abs(values['effort']-float(planning_limit.get('effort')))>1e-6:raise RuntimeError('Calibrated Gazebo/MoveIt effort mismatch: '+label)
  found[label]=values
 if len(found)!=5:raise RuntimeError('Gazebo runtime arm joint-axis set is incomplete')
 return found
