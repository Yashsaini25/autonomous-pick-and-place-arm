"""Classify the active MoveIt robot description against approved generated models."""
import hashlib
import math
from pathlib import Path
import time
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
ARM_JOINTS = tuple(f'joint_{index}' for index in range(1, 6))
STATE_SERVICE = '/world/empty/state'
STATE_TIMEOUT_MS = 4000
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

def read_profile(node, *, audit=None, check=None):
 request=GetParameters.Request();request.names=['robot_description']
 response=node.call(GetParameters,'/move_group/get_parameters',request)
 if len(response.values)!=1 or not response.values[0].string_value:raise RuntimeError('Active robot description unavailable')
 xml=response.values[0].string_value
 profile=classify(xml);verify_gazebo(xml, audit=audit, check=check)
 node.performance_profile = profile if profile in VELOCITIES else 'reference'
 return 'provisional_actuators' if profile in VELOCITIES else profile


def verify_gazebo(xml, gz=None, *, audit=None, check=None):
 """Require a new, unique set of Gazebo arm axes matching the active model."""
 gz = gz if gz is not None else GazeboNode()
 if audit is None:
  ok, state = gz.request(STATE_SERVICE, Empty(), Empty, SerializedStepMap, STATE_TIMEOUT_MS)
  if not ok:
   raise RuntimeError('Gazebo runtime joint-axis readback unavailable')
  return compare_gazebo_axes(xml, state)

 if check is None:
  raise ValueError('Audited joint-axis retry requires a stationary guard check')
 for attempt in (1, 2):
  fields = dict(attempt=attempt, service=STATE_SERVICE, timeout_ms=STATE_TIMEOUT_MS)
  try:
   check()
  except Exception as error:
   audit(dict(event='guard_check_failed', monotonic_ns=time.monotonic_ns(),
              error_type=type(error).__name__, error=str(error), **fields))
   raise
  audit(dict(event='request', monotonic_ns=time.monotonic_ns(), **fields))
  start = time.monotonic_ns()
  try:
   ok, payload = gz.request_raw(STATE_SERVICE, Empty().SerializeToString(),
                                Empty.DESCRIPTOR.full_name, SerializedStepMap.DESCRIPTOR.full_name,
                                STATE_TIMEOUT_MS)
  except Exception as error:
   audit(dict(event='request_error', start_monotonic_ns=start, end_monotonic_ns=time.monotonic_ns(),
              error_type=type(error).__name__, error=str(error), **fields))
   raise
  end = time.monotonic_ns()
  retry = not ok and not payload and attempt == 1
  audit(dict(event='result', start_monotonic_ns=start, end_monotonic_ns=end,
             transport_ok=ok, response_bytes=len(payload), retry=retry,
             sha256=hashlib.sha256(payload).hexdigest() if payload else None, **fields))
  if retry:
   continue
  if not ok:
   break
  try:
   state = SerializedStepMap.FromString(payload)
   axes = compare_gazebo_axes(xml, state, verify_direction=True)
   check()
  except Exception as error:
   audit(dict(event='validation_failed', monotonic_ns=time.monotonic_ns(),
              error_type=type(error).__name__, error=str(error), **fields))
   raise
  audit(dict(event='validated', monotonic_ns=time.monotonic_ns(), axes=axes, **fields))
  return axes
 raise RuntimeError('Gazebo runtime joint-axis readback unavailable')


def compare_gazebo_axes(xml, state, *, verify_direction=False):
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
  if label not in ARM_JOINTS:continue
  if label in found:raise RuntimeError('Duplicate Gazebo arm joint name: '+label)
  component=entity.components.get(AXIS_COMPONENT)
  if component is None:raise RuntimeError('Missing Gazebo joint-axis component: '+label)
  axis=Axis();axis.ParseFromString(component.component)
  limit=expected.find("joint[@name='%s']/limit"%label)
  if limit is None:raise RuntimeError('MoveIt arm limit unavailable: '+label)
  values={'effort':axis.limit_effort,'velocity':axis.limit_velocity,'lower':axis.limit_lower,'upper':axis.limit_upper}
  for key,value in values.items():
   if not math.isfinite(value) or abs(value-float(limit.get(key)))>1e-6:
    raise RuntimeError('Gazebo/MoveIt '+label+' '+key+' limit mismatch')
  planning_limit=planning.find("joint[@name='%s']/limit"%label)
  for key in ('velocity','lower','upper'):
   if abs(values[key]-float(planning_limit.get(key)))>1e-6:raise RuntimeError('Gazebo/MoveIt '+label+' '+key+' limit mismatch')
  if calibrated and abs(values['effort']-float(planning_limit.get('effort')))>1e-6:raise RuntimeError('Calibrated Gazebo/MoveIt effort mismatch: '+label)
  if verify_direction:
   direction = (axis.xyz.x, axis.xyz.y, axis.xyz.z)
   physical = expected.find(f"joint[@name='{label}']/axis")
   intended = planning.find(f"joint[@name='{label}']/axis")
   if not axis.HasField('xyz') or axis.xyz_expressed_in:
    raise RuntimeError(f'Gazebo arm axis direction or joint frame unavailable: {label}')
   for profile_axis in (physical, intended):
    target = tuple(map(float, profile_axis.get('xyz').split()))
    if not all(math.isfinite(value) and abs(value-matched)<=1e-6
               for value, matched in zip(direction, target, strict=True)):
     raise RuntimeError(f'Gazebo/MoveIt {label} axis direction mismatch')
   values['xyz'] = direction
  found[label]=values
 missing = sorted(set(ARM_JOINTS)-found.keys())
 if missing:raise RuntimeError('Gazebo runtime arm joint-axis set is incomplete: '+', '.join(missing))
 return found
