"""Optional provisional arm effort tags; not a validated hardware torque model."""
import os
from xml.etree import ElementTree as ET

LIMITS = {'joint_1': 1.0, 'joint_2': 1.0, 'joint_3': 1.0,
          'joint_4': 0.17, 'joint_5': 0.17}

def apply(xml, mode=None):
    mode = mode or os.environ.get('ROBOT_ACTUATOR_PROFILE', 'baseline')
    if mode == 'baseline':
        return xml
    if mode != 'provisional':
        raise ValueError('Unknown actuator profile: ' + mode)
    root = ET.fromstring(xml)
    for name, effort in LIMITS.items():
        joint = root.find("joint[@name='%s']/limit" % name)
        if joint is None:
            raise ValueError('Missing arm joint limit: ' + name)
        joint.set('effort', str(effort))
        interface = root.find("ros2_control/joint[@name='%s']" % name)
        if interface is not None and interface.find("state_interface[@name='effort']") is None:
            ET.SubElement(interface, 'state_interface', {'name': 'effort'})
    return ET.tostring(root, encoding='unicode')

# Free-space execution applies an additional scaling factor to these arm limits.
VELOCITIES = {'reference': .5, 'velocity-0.75': .75, 'velocity-1': 1.,
              'velocity-1.5': 1.5, 'velocity-2': 2., 'velocity-3': 3.}


def apply_velocity(xml, profile=None):
    profile = os.environ.get('ROBOT_PERFORMANCE_PROFILE', 'reference') if profile is None else profile
    velocity = VELOCITIES[profile]
    if profile == 'reference':
        return xml
    root = ET.fromstring(xml)
    for name in LIMITS:
        limit = root.find(f"joint[@name='{name}']/limit")
        if limit is None:
            raise ValueError(f'Missing arm joint limit: {name}')
        limit.set('velocity', str(velocity))
    return ET.tostring(root, encoding='unicode')
