"""Render the five-position layout in a separate, static Gazebo world."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
from uuid import uuid4
from xml.etree import ElementTree as ET

from capture import CAMERAS, capture, Node
from station import ROOT
from layout import build, make_sdf, validate


def static_world():
    _, specs, _, slots = build(5)
    validate(specs, slots)
    sdf = ET.fromstring("""<sdf version="1.12">
      <world name="workstation_preview">
        <plugin filename="gz-sim-scene-broadcaster-system"
                name="gz::sim::systems::SceneBroadcaster"/>
        <scene><grid>false</grid><ambient>.55 .55 .55 1</ambient></scene>
        <light name="sun" type="directional">
          <cast_shadows>false</cast_shadows>
          <diffuse>.85 .86 .88 1</diffuse><specular>.18 .18 .18 1</specular>
          <direction>-.35 .5 -.8</direction>
        </light>
      </world>
    </sdf>""")
    world = sdf.find('world')
    robot_dir = ROOT/'src'/'six_dof_robot_description'
    converted = subprocess.check_output(
        ['gz', 'sdf', '-p', str(robot_dir/'urdf'/'robot_fourbar_moveit.urdf')], text=True)
    robot = ET.fromstring(converted).find('model')
    robot.set('name', 'robot_visual_reference')
    ET.SubElement(robot, 'static').text = 'true'
    for uri in robot.findall('.//visual//uri'):
        uri.text = (robot_dir/uri.text.split('/six_dof_robot_description/', 1)[1]).as_uri()
    # Swing the rendered arm over the front of the board so the overhead
    # camera can see all six painted slot outlines.
    robot.find("link[@name='link_1']/pose").text = '0 0 0 0 0 1.15'
    for joint in robot.findall('joint'):
        # Preserve the zero-angle kinematic transforms as ordinary SDF frames.
        parent = joint.findtext('parent')
        frame = ET.SubElement(robot, 'frame', name=joint.get('name'),
                              attached_to='__model__' if parent=='world' else parent)
        frame.append(joint.find('pose'))
        robot.remove(joint)
    world.append(robot)
    for spec in specs:
        model = ET.fromstring(make_sdf(spec, slots)).find('model')
        model.find('static').text = 'true'
        world.append(model)
    for model in world.findall('model'):
        for link in model.findall('link'):
            for item in list(link):
                if item.tag in ('collision','inertial'):
                    link.remove(item)
    return ET.ElementTree(sdf)


def render(output):
    output.mkdir()
    os.environ['GZ_PARTITION'] = f'station-visual-only-{uuid4().hex}'
    with TemporaryDirectory(prefix='station-visual-') as temporary:
        path = Path(temporary)/'station.sdf'
        static_world().write(path, encoding='utf-8', xml_declaration=True)
        with (output/'server.log').open('w') as log:
            server = subprocess.Popen(['gz','sim','-s','-r',str(path)], stdout=log,
                                      stderr=subprocess.STDOUT, start_new_session=True)
            try:
                deadline = time.monotonic()+20.
                node = Node()
                while '/world/workstation_preview/scene/info' not in node.service_list():
                    if server.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError('Static Gazebo world did not start. See server.log.')
                    time.sleep(.5)
                for name, camera in CAMERAS.items():
                    if name == 'overhead':
                        camera = '0.025 0.025 0.65 0 1.57079632679 1.57079632679'
                    else:
                        camera = '.39 .39 .59 0 .79 -2.42'
                    capture(output/f'five-layout-{name}.png', camera)
            finally:
                if server.poll() is None:
                    os.killpg(server.pid, signal.SIGTERM)
                    try:
                        server.wait(timeout=8.)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGKILL)
                        server.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    render(parser.parse_args().directory)
