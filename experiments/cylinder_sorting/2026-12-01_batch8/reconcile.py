"""Restore the seeded cylinder pose and verify independent scene readbacks."""
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'experiments/yaw_sweep'),
                str(ROOT / 'src/robot_arm_control')]
import rclpy
from gz.transport import Node
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean
from restore_scene import read_poses
from robot_arm_control.reset_pick_start import ResetPickStart
from sim_probe import moveit_scene, controller_states
from restore_cylinder_scene import objects, available_memory
from sorting_layout import load
from set_pose_checked import apply

def xyz(p):
    return (p.position.x, p.position.y, p.position.z)

def main():
    available_memory()
    spec = objects(load())[-1]
    gz = Node()
    event = apply(gz, spec.name, spec.xyz, always_poll=True)
    time.sleep(1.)
    measured = read_poses(gz, {spec.name}, settle_seconds=1.)[spec.name]
    if math.dist(xyz(measured), spec.xyz) > .0001:
        raise RuntimeError(f'Gazebo readback {xyz(measured)} differs from target {spec.xyz} by more than 0.1 mm')
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = ResetPickStart('batch6_reconcile_readback')
    try:
        scene = moveit_scene(node)
        obj = next(o for o in scene.world.collision_objects if o.id == spec.name)
        if math.dist(xyz(obj.pose), xyz(measured)) > .0001:
            raise RuntimeError(f'MoveIt cylinder {xyz(obj.pose)} differs from Gazebo {xyz(measured)} by more than 0.1 mm')
        report = {'target_xyz_m': spec.xyz, 'gazebo_xyz_m': xyz(measured),
                  'moveit_xyz_m': xyz(obj.pose), 'set_pose': event,
                  'controller_states': controller_states(node)}
        Path(__file__).with_name('reconcile.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
