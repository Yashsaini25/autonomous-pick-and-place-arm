#!/usr/bin/env python3
"""Preview a MoveIt ground object; change the scene only with --apply."""

import argparse
from datetime import datetime
import math
from pathlib import Path

from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import (
    ApplyPlanningScene, GetPlanningScene, GetStateValidity,
)
import rclpy
from rclpy.node import Node
from rclpy.serialization import serialize_message
from shape_msgs.msg import SolidPrimitive

if __package__:
    from .ground_geometry import GROUND_CENTER, GROUND_FRAME, GROUND_ID, GROUND_SIZE
else:
    from ground_geometry import GROUND_CENTER, GROUND_FRAME, GROUND_ID, GROUND_SIZE


def ground_object():
    """Match Gazebo's 100 m square ground with its top at world z=0."""
    ground = CollisionObject()
    ground.id = GROUND_ID
    ground.header.frame_id = GROUND_FRAME
    ground.operation = CollisionObject.ADD
    ground.pose.orientation.w = 1.0
    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = list(GROUND_SIZE)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = GROUND_CENTER
    pose.orientation.w = 1.0
    ground.primitives = [primitive]
    ground.primitive_poses = [pose]
    return ground


def composed_pose(parent, child):
    """Compose two poses, rejecting malformed or non-unit quaternions."""
    def quaternion(pose):
        q = pose.orientation
        values = (q.x, q.y, q.z, q.w)
        if (not all(math.isfinite(v) for v in values) or
                not math.isclose(sum(v*v for v in values), 1.0,
                                 rel_tol=0.0, abs_tol=1e-6)):
            raise ValueError('Pose has an invalid quaternion')
        norm = math.sqrt(sum(v*v for v in values))
        return tuple(v/norm for v in values)

    x, y, z, w = quaternion(parent)
    a, b, c, d = quaternion(child)
    v = child.position
    tx, ty, tz = (2*(y*v.z-z*v.y), 2*(z*v.x-x*v.z),
                  2*(x*v.y-y*v.x))
    p = parent.position
    position = (p.x+v.x+w*tx+y*tz-z*ty,
                p.y+v.y+w*ty+z*tx-x*tz,
                p.z+v.z+w*tz+x*ty-y*tx)
    rotation = (w*a+x*d+y*c-z*b, w*b-x*c+y*d+z*a,
                w*c+x*b-y*a+z*d, w*d-x*a-y*b-z*c)
    if not all(math.isfinite(v) for v in position):
        raise ValueError('Pose has a non-finite position')
    return position, rotation


def same_ground(received, expected):
    """Compare box placement after composing object and primitive poses."""
    if (received.header.frame_id != expected.header.frame_id or
            len(received.primitives) != 1 or
            len(received.primitive_poses) != 1 or
            received.meshes or received.mesh_poses or
            received.planes or received.plane_poses):
        return False
    actual_box = received.primitives[0]
    wanted_box = expected.primitives[0]
    if (actual_box.type != wanted_box.type or
            len(actual_box.dimensions) != 3 or
            not all(math.isclose(a, b, rel_tol=0.0, abs_tol=1e-9)
                    for a, b in zip(actual_box.dimensions,
                                    wanted_box.dimensions))):
        return False
    try:
        actual_p, actual_q = composed_pose(
            received.pose, received.primitive_poses[0])
        wanted_p, wanted_q = composed_pose(
            expected.pose, expected.primitive_poses[0])
    except ValueError:
        return False
    return (all(math.isclose(a, b, rel_tol=0.0, abs_tol=1e-9)
                for a, b in zip(actual_p, wanted_p)) and
            any(all(math.isclose(a, sign*b, rel_tol=0.0, abs_tol=1e-9)
                    for a, b in zip(actual_q, wanted_q))
                for sign in (1, -1)))


class GroundScene(Node):
    """Read or add planning geometry without commanding robot motion."""

    def __init__(self):
        super().__init__('planning_ground')

    def call(self, service_type, name, request):
        """Call a service with bounded waiting."""
        client = self.create_client(service_type, name)
        try:
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f'Service unavailable: {name}')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
            if not future.done():
                future.cancel()
                raise TimeoutError(f'Service timed out: {name}')
            result = future.result()
            if result is None:
                raise RuntimeError(f'Empty response: {name}')
            return result
        finally:
            self.destroy_client(client)

    def read_scene(self):
        """Read all scene components for backup and preservation checks."""
        request = GetPlanningScene.Request()
        request.components.components = 1023
        return self.call(
            GetPlanningScene, '/get_planning_scene', request).scene

    def run(self, apply):
        """Preview by default; add only ground after an explicit apply flag."""
        before = self.read_scene()
        ground = ground_object()
        existing = {obj.id: obj for obj in before.world.collision_objects}
        print('Current objects:', sorted(existing))
        print('Proposed ground: world frame, 100 x 100 x 0.1 m box, '
              'top surface z=0 m')
        if ground.id in existing:
            # Verify equivalent geometry, but never overwrite an existing ID.
            if not same_ground(existing[ground.id], ground):
                raise RuntimeError('Existing ground geometry differs; '
                                   'nothing changed')
            print('Existing ground geometry verified: top surface z=0 m. '
                  'Nothing changed.')
            return 0
        if not apply:
            print('Preview only. Nothing changed. Use --apply only after '
                  'approval to update the MoveIt planning scene.')
            return 0
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        backup = Path('/tmp') / f'moveit_scene_before_ground_{stamp}.cdr'
        with backup.open('xb') as stream:
            stream.write(serialize_message(before))
        backup.chmod(0o600)
        print('Full scene backup:', backup)
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [ground]
        result = self.call(
            ApplyPlanningScene, '/apply_planning_scene', request)
        if not result.success:
            raise RuntimeError('MoveIt rejected the ground scene update')
        after = self.read_scene()
        objects = {obj.id: obj for obj in after.world.collision_objects}
        if ground.id not in objects:
            raise RuntimeError('Ground missing after successful update response')
        # MoveIt may move a primitive's transform into the object pose.
        received = objects[ground.id]
        if not same_ground(received, ground):
            raise RuntimeError('Ground geometry verification failed')
        for name, obj in existing.items():
            if (name not in objects or
                    serialize_message(obj) != serialize_message(objects[name])):
                raise RuntimeError(f'Existing object changed: {name}')
        if (before.allowed_collision_matrix != after.allowed_collision_matrix or
                before.robot_state.attached_collision_objects !=
                after.robot_state.attached_collision_objects):
            raise RuntimeError('Collision matrix or attached objects changed')
        print('Ground added and verified; existing objects and collision '
              'permissions preserved.')
        validity = GetStateValidity.Request()
        validity.robot_state = after.robot_state
        response = self.call(
            GetStateValidity, '/check_state_validity', validity)
        print('Current full-robot state valid:', response.valid)
        for contact in response.contacts:
            print('Contact:', contact.contact_body_1, contact.contact_body_2)
        print('No Gazebo changes or motion commands were sent.')
        return 0 if response.valid else 2


def main():
    """Require an explicit flag for the only scene-changing operation."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true',
                        help='Add ground to MoveIt; otherwise preview only')
    args = parser.parse_args()
    rclpy.init()
    node = GroundScene()
    try:
        return node.run(args.apply)
    except (RuntimeError, TimeoutError, OSError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
