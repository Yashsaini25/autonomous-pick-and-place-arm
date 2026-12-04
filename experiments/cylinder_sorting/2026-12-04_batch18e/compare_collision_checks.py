"""Replay the same archived descent samples with and without distance diagnostics."""
import argparse
import json
from pathlib import Path
import tarfile
import tempfile
import time

import numpy as np
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory

from analyze import HERE, w
from runtime_profile import SOURCE, actuator, mass


def compare(archive):
    outcomes = {}
    with tarfile.open(archive) as source, tempfile.TemporaryDirectory(prefix='batch18e-') as directory:
        urdf = Path(directory) / SOURCE.name
        urdf.write_text(actuator(mass(SOURCE.read_text(), 'realistic'), 'provisional'))
        srdf = w.p.held.SRC / 'six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
        model = w.p.held.RobotModel(str(urdf), str(srdf))
        for name in ('fast_01', 'fast_07'):
            prefix = f'qualification.candidates/{name}'
            scene = deserialize_message(source.extractfile(prefix+'.scene.cdr').read(), PlanningScene)
            path = deserialize_message(source.extractfile(prefix+'.trajectory_01.cdr').read(), JointTrajectory)
            scene.robot_state = w.p.state_at(scene.robot_state, np.asarray(path.points[0].positions),
                                            w.p.load_pick_inputs()[1](1.-.025/1.14))
            rows = []
            for distance in (True, False):
                check = w.c.Check(w.p.local_scene(scene, model), distance=distance)
                decisions = []
                started = time.monotonic()

                def inspect(q):
                    try:
                        check(w.p.state_at(scene.robot_state, q))
                    except w.c.Rejected:
                        decisions.append(False)
                    else:
                        decisions.append(True)

                w.p.replay(path, inspect, .5, 1.)
                rows.append((decisions, time.monotonic()-started))
            if rows[0][0] != rows[1][0]:
                raise RuntimeError(f'Collision decisions changed for {name}')
            outcomes[name] = dict(samples=len(rows[0][0]), colliding=rows[0][0].count(False),
                                  with_distance_wall_s=rows[0][1], boolean_wall_s=rows[1][1])
    return outcomes


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    archive = HERE.parent / '2026-12-03_batch18b' / 'retry_evidence.tar.gz'
    args.output.write_text(json.dumps(compare(archive), indent=2, allow_nan=False) + '\n')
