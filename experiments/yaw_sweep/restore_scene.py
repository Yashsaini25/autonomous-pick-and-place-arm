#!/usr/bin/env python3
"""Restore the saved pick/place objects in the running Gazebo and MoveIt scenes."""

import argparse
import math
from pathlib import Path
import sys
import threading
import time
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'src/robot_arm_control'))
from robot_arm_control.ground_geometry import GROUND_CENTER, GROUND_FRAME, GROUND_ID, GROUND_SIZE

ASSETS = HERE / '2026-11-24_scene_restore'
WORLD = '/world/empty'
# Supports must be created before the dynamic cube.
TARGETS = {
    'pick_cube_support_01': ((0.07046139264003744, 0.14100420986549217, 0.020), 0.),
    'place_cube_support_01': ((0.135, 0.070, 0.020), 0.),
    'pick_cube_01': ((0.07046139264003744, 0.14100420986549217, 0.050), -2.5),
}


def load_definitions():
    """Change only the archived model's world pose and read its box size."""
    definitions = {}
    for name, (xyz, yaw) in TARGETS.items():
        root = ET.parse(ASSETS / f'{name}.sdf').getroot()
        model = root.find('model')
        if model is None or model.get('name') != name:
            raise ValueError(f'Unexpected model in {name}.sdf')
        model.find('pose').text = ' '.join(map(str, (*xyz, 0, 0, math.radians(yaw))))
        size = tuple(map(float, model.findtext('link/collision/geometry/box/size').split()))
        definitions[name] = ET.tostring(root, encoding='unicode'), size
    return definitions


def read_poses(transport, names, settle_seconds=0.):
    """Read fresh world poses and optionally wait for simulated settling time."""
    from gz.msgs.pose_v_pb2 import Pose_V

    ready = threading.Event()
    first_stamp = None
    measured = {}

    def receive(message):
        nonlocal first_stamp, measured
        if ready.is_set():
            return
        poses = {pose.name: pose for pose in message.pose if pose.name in names}
        if poses.keys() != names:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        if first_stamp is None:
            first_stamp = stamp
        if stamp - first_stamp >= settle_seconds:
            measured = poses
            ready.set()

    topic = f'{WORLD}/pose/info'
    transport.subscribe(Pose_V, topic, receive)
    try:
        if not ready.wait(20):
            raise TimeoutError(f'Gazebo pose stream did not verify: {", ".join(sorted(names))}')
    finally:
        transport.unsubscribe(topic)
    return measured


def verify_poses(poses):
    """Check cube seating and yaw, and both supports' fixed poses."""
    for name, pose in poses.items():
        target_xyz, target_yaw = TARGETS[name]
        xyz = pose.position.x, pose.position.y, pose.position.z
        q = pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w*q.z + q.x*q.y),
                                      1 - 2 * (q.y*q.y + q.z*q.z)))
        half_yaw = math.radians(target_yaw) / 2
        dot = abs(q.w * math.cos(half_yaw) + q.z * math.sin(half_yaw))
        rotation_error = math.degrees(2 * math.acos(min(1., dot)))
        print(f'{name}: XYZ ({xyz[0]:.9f}, {xyz[1]:.9f}, {xyz[2]:.9f}) m, '
              f'yaw {yaw:.6f}°', flush=True)
        dynamic = name == 'pick_cube_01'
        if (math.dist(xyz, target_xyz) > (0.0003 if dynamic else 0.00005) or
                rotation_error > (0.25 if dynamic else 0.01)):
            raise RuntimeError(f'{name} is outside the restored pose tolerance')


def restore_gazebo(definitions):
    from gz.msgs.boolean_pb2 import Boolean
    from gz.msgs.empty_pb2 import Empty
    from gz.msgs.entity_factory_pb2 import EntityFactory
    from gz.msgs.scene_pb2 import Scene
    from gz.transport import Node

    transport = Node()
    ok, scene = transport.request(f'{WORLD}/scene/info', Empty(), Empty, Scene, 5000)
    if not ok:
        raise RuntimeError('Could not list Gazebo models in world empty')
    models = {model.name for model in scene.model}
    existing = models & TARGETS.keys()
    if existing:
        verify_poses(read_poses(transport, existing))
    for name, (sdf, _) in definitions.items():
        if name not in models:
            request = EntityFactory(name=name, sdf=sdf, allow_renaming=False)
            ok, response = transport.request(
                f'{WORLD}/create', request, EntityFactory, Boolean, 5000)
            if not ok or not response.data:
                raise RuntimeError(f'Gazebo did not confirm creation of {name}; check before retrying')
    # Allow at least three seconds on both clocks, then read independent poses.
    start = time.monotonic()
    names = TARGETS.keys()
    read_poses(transport, names, settle_seconds=3.)
    time.sleep(max(0., 3. - (time.monotonic() - start)))
    poses = read_poses(transport, names)
    verify_poses(poses)
    return poses


def sync_moveit(definitions, measured):
    """Apply the original world-object diff using the project's scene service client."""
    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive
    from robot_arm_control.planning_ground import ground_object, same_ground
    from robot_arm_control.reset_pick_start import ResetPickStart

    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = ResetPickStart('restore_pick_place_scene')
    try:
        before = node.scene()
        ground = ground_object()
        restore_ids = {*TARGETS, ground.id}
        if any(obj.object.id in restore_ids for obj in before.robot_state.attached_collision_objects):
            raise RuntimeError('A restore object is attached in MoveIt')
        existing_ground = next((obj for obj in before.world.collision_objects
                                if obj.id == ground.id), None)
        if existing_ground is not None and not same_ground(existing_ground, ground):
            raise RuntimeError('Existing MoveIt ground differs from the standard definition')
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        objects = [ground]
        for name, pose in measured.items():
            obj = CollisionObject(id=name, operation=CollisionObject.ADD)
            obj.header.frame_id = 'world'
            for axis in ('x', 'y', 'z'):
                setattr(obj.pose.position, axis, getattr(pose.position, axis))
            for axis in ('x', 'y', 'z', 'w'):
                setattr(obj.pose.orientation, axis, getattr(pose.orientation, axis))
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
                                             dimensions=list(definitions[name][1]))]
            local_pose = Pose()
            local_pose.orientation.w = 1.
            obj.primitive_poses = [local_pose]
            objects.append(obj)
        request.scene.world.collision_objects = objects if existing_ground is None else objects[1:]
        if not node.call(ApplyPlanningScene, '/apply_planning_scene', request).success:
            raise RuntimeError('MoveIt rejected the restored objects')
        after = {obj.id: obj for obj in node.scene().world.collision_objects}
        for obj in objects:
            if obj.id not in after or not same_ground(after[obj.id], obj):
                raise RuntimeError(f'MoveIt readback did not match the expected pose and box for {obj.id}')
        print('Verified the three Gazebo objects and the standard ground in MoveIt.', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true',
                        help='Read the SDF assets and print targets without connecting to either scene')
    args = parser.parse_args()
    try:
        definitions = load_definitions()
        if args.dry_run:
            for name, (_, size) in definitions.items():
                xyz, yaw = TARGETS[name]
                print(f'{name}: box {size} m at {xyz} m, yaw {yaw:g}°, from {name}.sdf')
            print(f'{GROUND_ID}: box {GROUND_SIZE} m at {GROUND_CENTER} m in {GROUND_FRAME}, '
                  'yaw 0°, top z=0 m, MoveIt only')
            return 0
        measured = restore_gazebo(definitions)
        try:
            sync_moveit(definitions, measured)
        except (RuntimeError, TimeoutError) as error:
            raise RuntimeError(f'Gazebo restored; MoveIt sync incomplete: {error}') from error
    except (ImportError, OSError, ValueError, RuntimeError, ET.ParseError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
