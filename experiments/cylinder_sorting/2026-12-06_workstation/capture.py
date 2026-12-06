"""Capture two live workstation views using Gazebo's screenshot service."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import time

from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.stringmsg_pb2 import StringMsg
from gz.transport import Node

CAMERAS = {
    'overhead': '-0.005 0.05 0.72 0 1.57079632679 1.57079632679',
    'perspective': '0.33 -0.42 0.61 0 0.765 2.19',
}


def capture(output, camera):
    title = f'Workstation Snapshot {os.getpid()}'
    config = f"""<?xml version="1.0"?>
<window>
    <title>{title}</title>
    <width>990</width><height>760</height>
    <dialog_on_exit>false</dialog_on_exit>
</window>
<plugin filename="MinimalScene" name="3D View">
    <gz-gui><property type="bool" key="showTitleBar">false</property></gz-gui>
    <engine>ogre2</engine><scene>scene</scene>
    <ambient_light>0.44 0.44 0.44</ambient_light>
    <background_color>0.88 0.89 0.91</background_color>
    <camera_pose>{camera}</camera_pose>
</plugin>
<plugin filename="GzSceneManager" name="Scene Manager">
    <gz-gui>
        <property key="state" type="string">floating</property>
        <property key="width" type="double">5</property>
        <property key="height" type="double">5</property>
        <property key="showTitleBar" type="bool">false</property>
    </gz-gui>
</plugin>
<plugin filename="Screenshot" name="Screenshot">
    <gz-gui><property key="state" type="string">floating</property></gz-gui>
</plugin>
"""
    with TemporaryDirectory(prefix='workstation-camera-') as temporary:
        path = Path(temporary)/'camera.config'
        path.write_text(config)
        env = dict(os.environ, QT_QPA_PLATFORM='xcb')
        with output.with_suffix('.log').open('w') as log:
            process = subprocess.Popen(['gz', 'sim', '-g', '--gui-config', str(path)],
                                       env=env, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            try:
                deadline = time.monotonic()+35.
                node = Node()
                while '/gui/screenshot' not in node.service_list() and time.monotonic() < deadline:
                    if process.poll() is not None:
                        raise RuntimeError('Gazebo graphics client exited before capture')
                    time.sleep(.5)
                time.sleep(3.)
                ok, reply = node.request('/gui/screenshot', StringMsg(data=str(Path(temporary))),
                                         StringMsg, Boolean, 3000)
                if not ok or not reply.data:
                    raise RuntimeError('Gazebo rejected the screenshot request')
                for _ in range(20):
                    shots = list(Path(temporary).glob('*.png'))
                    if len(shots) == 1 and shots[0].stat().st_size > 0:
                        output.write_bytes(shots[0].read_bytes())
                        return
                    time.sleep(.5)
                raise RuntimeError('Gazebo did not save a screenshot in its capture directory')
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
                    try:
                        process.wait(timeout=8.)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('stage', choices=('before', 'after', 'stopped'))
    args = parser.parse_args()
    for name, pose in CAMERAS.items():
        capture(args.directory/f'{args.stage}-{name}.png', pose)
