"""Run the exact gripper subtree on a fixed wrist, without MoveIt or ROS commands."""
import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

from run_bench import EXPERIMENTS, HERE, run

ROOT = EXPERIMENTS.parents[1]
sys.path[:0] = [str(HERE.parent), str(ROOT / 'src/robot_arm_control')]
from reduced_gripper import JOINTS, ReducedGripper
from robot_arm_control.mass_profile import apply as apply_mass

DESCRIPTION = ROOT / 'src/six_dof_robot_description'


def create_world(output, scenario, plugin, step, stiffness, position_gain):
    source = (DESCRIPTION / 'urdf/robot_fourbar_moveit_gazebo.urdf').read_text()
    robot = ET.fromstring(apply_mass(source, 'realistic'))
    keep_links = {'world', 'link_5', 'gripper_servo_fixed', 'gripper_servo_mount',
                  'gear_1', 'gear_2', 'finger_1', 'finger_2', 'guide_left', 'guide_right'}
    for element in list(robot):
        if element.tag == 'link' and element.get('name') in keep_links:
            continue
        if (element.tag == 'joint' and element.find('parent').get('link') in keep_links
                and element.find('child').get('link') in keep_links):
            continue
        robot.remove(element)
    grasp = json.loads((HERE.parent / 'geometry_metrics.json').read_text())['inputs']
    linkage = ReducedGripper()
    values = linkage.base | dict(zip(linkage.kin.names, grasp['arm_rad'], strict=True))
    wrist = linkage.kin.transforms(values)['link_5']
    fixed = ET.SubElement(robot, 'joint', {'name': 'bench_wrist', 'type': 'fixed'})
    ET.SubElement(fixed, 'parent', link='world')
    ET.SubElement(fixed, 'child', link='link_5')
    pitch = math.atan2(-wrist[2, 0], math.hypot(wrist[0, 0], wrist[1, 0]))
    if abs(math.cos(pitch)) < 1e-6:
        raise RuntimeError('Fixed wrist rotation is at an Euler singularity')
    roll = math.atan2(wrist[2, 1], wrist[2, 2])
    yaw = math.atan2(wrist[1, 0], wrist[0, 0])
    ET.SubElement(fixed, 'origin', xyz=' '.join(map(str, wrist[:3, 3])),
                  rpy=f'{roll} {pitch} {yaw}')
    for mesh in robot.findall('.//mesh'):
        name = mesh.get('filename').removeprefix('package://six_dof_robot_description/')
        mesh.set('filename', str(DESCRIPTION / name))
    converter_input = output / 'fixed_wrist.urdf'
    ET.ElementTree(robot).write(converter_input, encoding='unicode')
    converted = subprocess.run(['gz', 'sdf', '-p', str(converter_input)],
                               capture_output=True, text=True, check=True, timeout=12)
    model = ET.fromstring(converted.stdout).find('model')
    if model is None or {j.get('name') for j in model.findall('joint')} != {*JOINTS, 'bench_wrist'}:
        raise RuntimeError('Converted fixed-wrist model does not have the expected joint set')
    with (HERE.parent / 'geometry.csv').open() as stream:
        reader = csv.DictReader(stream)
        columns = ('theta_rad', 'joint_2_rad', 'joint_3_rad', 'joint_4_rad', 'guide_left_rad', 'guide_right_rad')
        curve = [' '.join(row[k] for k in columns) for row in reader]
    (output / 'rotary_curve.dat').write_text('\n'.join(curve) + '\n')
    world = ET.fromstring(f"""<sdf version="1.12"><world name="rotary_bench">
      <gravity>0 0 -9.81</gravity>
      <physics name="bench" type="ignored"><max_step_size>{step}</max_step_size><real_time_factor>1</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      </world></sdf>""")
    world.find('world').append(model)
    controller = ET.SubElement(model, 'plugin', filename=plugin.name, name='bench::RotaryLinkage')
    for key, value in {'curve': output/'rotary_curve.dat', 'output': output/(scenario+'.csv'),
                       'stiffness': stiffness,
                       'position_gain': position_gain,
                       'has_cylinder': str(scenario != 'rotary_unloaded').lower(),
                       'pull_test': str(scenario == 'rotary_pull').lower()}.items():
        ET.SubElement(controller, key).text = str(value)
    if scenario != 'rotary_unloaded':
        cylinder = ET.parse(EXPERIMENTS / '2026-11-27_plan_only/sorting_cylinder.sdf').find('model')
        cylinder.find('pose').text = '0.0380418 0.1354138 0.050001 0 0 0'
        world.find('world').append(cylinder)
        world.find('world').append(ET.fromstring("""<model name="bench_floor"><static>true</static>
          <pose>.03804 .13541 .035 0 0 0</pose><link name="floor"><collision name="surface">
          <geometry><box><size>.15 .15 .01</size></box></geometry></collision></link></model>"""))
    path = output / (scenario + '.sdf')
    ET.ElementTree(world).write(path, encoding='unicode')
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plugin', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('scenarios', nargs='+', choices=('rotary_unloaded', 'rotary_contact', 'rotary_pull'))
    parser.add_argument('--step', type=float, choices=(.001, .00025), default=.001)
    parser.add_argument('--stiffness', type=float, default=.15)
    parser.add_argument('--position-gain', type=float, default=.8)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    for scenario in args.scenarios:
        run(args.output.resolve(), args.plugin.resolve(strict=True), scenario, 8, args.step,
            world_builder=lambda *values: create_world(*values, stiffness=args.stiffness,
                                                       position_gain=args.position_gain))


if __name__ == '__main__':
    main()
