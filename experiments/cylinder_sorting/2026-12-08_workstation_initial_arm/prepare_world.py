"""Place the ordinary Gazebo spawn model in the passive startup world."""

import argparse
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET


def separate_visual_names(model):
    """Give visuals names distinct from collision elements in the world file."""
    for link in model.findall('link'):
        names = {part.get('name') for part in link if 'name' in part.attrib}
        collisions = {part.get('name') for part in link.findall('collision')}
        for visual in link.findall('visual'):
            name = visual.get('name')
            if name in collisions:
                replacement = f'{name}_visual'
                if replacement in names:
                    raise ValueError(f'Visual name {replacement} already exists in {model.get("name")}')
                visual.set('name', replacement)
                names.add(replacement)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('observer_world', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--initial-fixtures', action='store_true',
                        help='Include the six static fixtures from the three-color layout')
    parser.add_argument('--initial-scene-layout', type=Path,
                        help='Also include the three cylinders and save the expected scene')
    parser.add_argument('--reuse-initial-scene-layout', type=Path,
                        help='Reuse the verified IDs and poses from a previous initial scene')
    args = parser.parse_args()
    if args.initial_scene_layout is not None and not args.initial_fixtures:
        parser.error('--initial-scene-layout requires --initial-fixtures')
    if args.reuse_initial_scene_layout is not None and args.initial_scene_layout is None:
        parser.error('--reuse-initial-scene-layout requires an output layout')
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
    models = [model]
    if args.initial_fixtures:
        sorting = root / 'experiments/cylinder_sorting'
        sys.path[:0] = [str(sorting / '2026-12-06_workstation'),
                        str(sorting / '2026-12-06_presentation_multi_object')]
        from layout import build, load_initial_scene, make_sdf, scene_layout, validate

        _, specs, _, slots = (load_initial_scene(args.reuse_initial_scene_layout)
                              if args.reuse_initial_scene_layout is not None else build(3))
        validate(specs, slots)
        fixtures = [item for item in specs if not item.cylinder]
        existing_names = {item.get('name') for item in world.findall('model')}
        if len(fixtures) != 6 or existing_names & {item.name for item in specs}:
            raise ValueError('Expected six distinct new workstation fixtures')
        for item in specs if args.initial_scene_layout is not None else fixtures:
            model, = ET.fromstring(make_sdf(item, slots)).findall('model')
            static = model.findtext('static') == 'true'
            if model.get('name') != item.name or static != (not item.cylinder):
                raise ValueError(f'Unexpected initial model identity or static state: {item.name}')
            separate_visual_names(model)
            models.append(model)
            kind = 'cylinder' if item.cylinder else 'fixture'
            print(f'Initial {kind} {item.name} pose {model.findtext("pose")}')
        if args.initial_scene_layout is not None:
            with args.initial_scene_layout.open('x') as stream:
                json.dump(scene_layout(specs, slots), stream, indent=2)
                stream.write('\n')
    additions = b''.join(ET.tostring(item, encoding='utf-8') + b'\n  ' for item in models)
    args.output.write_bytes(world_text.replace(
        b'</world>', additions + b'</world>'))
    print('Initial world contains robotic_arm at the standard spawn pose (z = 0.05 m).')


if __name__ == '__main__':
    main()
