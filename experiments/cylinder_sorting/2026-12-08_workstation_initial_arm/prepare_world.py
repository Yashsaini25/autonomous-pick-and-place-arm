"""Place the ordinary Gazebo spawn model in the passive startup world."""

import argparse
import importlib.util
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('observer_world', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    spec = importlib.util.spec_from_file_location(
        'split_robot_launch', root / 'scripts/split_gazebo_robot.launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    os.environ.update(ROBOT_MASS_PROFILE='realistic', ROBOT_ACTUATOR_PROFILE='provisional',
                      ROBOT_CONTROLLER_PROFILE='gain-0.2', ROBOT_PERFORMANCE_PROFILE='velocity-1')
    robot_urdf, _, _ = launch.load_robot_launch().build_robot_descriptions()

    with TemporaryDirectory(prefix='workstation-initial-') as temp:
        urdf_file = Path(temp) / 'spawn.urdf'
        urdf_file.write_text(robot_urdf)
        sdf = subprocess.run(['gz', 'sdf', '-p', str(urdf_file)],
                             check=True, capture_output=True, text=True)
    document = ET.fromstring(sdf.stdout)
    model, = document.findall('model')
    model.set('name', 'robotic_arm')
    pose = model.find('pose')
    if pose is None:
        pose = ET.SubElement(model, 'pose')
    if pose.attrib:
        raise ValueError('The spawn model has a qualified pose that needs review')
    pose.text = '0 0 0.05 0 0 0'

    world_text = args.observer_world.read_bytes()
    _, prefix, xml = world_text.partition(b'\n<sdf version=')
    world = ET.fromstring(prefix + xml).find("world[@name='empty']")
    if world is None or world.findall("model[@name='robotic_arm']") or world_text.count(b'</world>') != 1:
        raise ValueError('Expected the passive empty world without the arm')
    if world.findall('include'):
        raise ValueError('Review relative model includes before moving this world')
    args.output.write_bytes(world_text.replace(
        b'</world>', ET.tostring(model, encoding='utf-8') + b'\n  </world>'))
    print('Initial world contains robotic_arm at the standard spawn pose (z = 0.05 m).')


if __name__ == '__main__':
    main()
