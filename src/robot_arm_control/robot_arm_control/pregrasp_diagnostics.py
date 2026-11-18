#!/usr/bin/env python3
"""Inspect midpoint IK and request plans; never execute or update the scene."""

import argparse
from copy import deepcopy
import json
import math
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from moveit_msgs.msg import Constraints, JointConstraint, PlanningSceneComponents
from moveit_msgs.srv import (
    GetMotionPlan, GetPlanningScene, GetPositionFK, GetPositionIK,
    GetStateValidity,
)
from rosidl_runtime_py.convert import message_to_ordereddict


def rotate(q, v):
    """Rotate a vector by a unit ROS quaternion."""
    x, y, z, w = q.x, q.y, q.z, q.w
    a, b, c = v
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz,
            c+w*tz+x*ty-y*tx)


class Diagnostics(Node):
    """Use only parameter, scene-read, kinematics, validity and plan services."""

    def __init__(self, args):
        super().__init__('pregrasp_diagnostics')
        self.args = args
        self._service_clients = {}

    def call(self, service_type, name, request, timeout=8.0):
        """Call a service with a bounded wall-clock wait."""
        if name not in self._service_clients:
            self._service_clients[name] = self.create_client(service_type, name)
        client = self._service_clients[name]
        if not client.wait_for_service(timeout_sec=4.0):
            raise RuntimeError(f'Service unavailable: {name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise TimeoutError(f'Service timed out: {name}')
        result = future.result()
        if result is None:
            raise RuntimeError(f'Empty response: {name}')
        return result

    def fk(self, state):
        """Read the achieved tool-link pose in the requested frame."""
        req = GetPositionFK.Request()
        req.header.frame_id = self.args.frame
        req.fk_link_names = [self.args.link]
        req.robot_state = state
        result = self.call(GetPositionFK, '/compute_fk', req)
        if result.error_code.val != 1 or not result.pose_stamped:
            raise RuntimeError(f'FK failed: {result.error_code}')
        return result.pose_stamped[0].pose

    def validity(self, state):
        """Check the entire supplied state using MoveIt's current scene."""
        req = GetStateValidity.Request()
        req.robot_state = state
        # Empty group checks the full robot, including the gripper.
        return self.call(GetStateValidity, '/check_state_validity', req)

    def midpoint(self, pose):
        """Compute the offset point from FK, without assuming orientation."""
        offset = rotate(pose.orientation, self.args.offset)
        return tuple(a+b for a, b in zip(
            (pose.position.x, pose.position.y, pose.position.z), offset))

    def run(self):
        """Separate IK, actual midpoint tolerance, validity and planning."""
        a = self.args
        req = GetParameters.Request()
        req.names = ['robot_description', 'robot_description_semantic',
                     'robot_description_kinematics.arm.position_only_ik',
                     'use_sim_time']
        params = self.call(GetParameters, '/move_group/get_parameters', req)
        model = ET.fromstring(params.values[0].string_value)
        semantic = ET.fromstring(params.values[1].string_value)
        group = semantic.find(f"group[@name='{a.group}']")
        if group is None or group.find('chain') is None:
            raise RuntimeError('Expected a chain planning group')
        chain = group.find('chain')
        if chain.get('tip_link') != a.link:
            raise RuntimeError('Requested link differs from group chain tip')
        by_child = {j.find('child').get('link'): j
                    for j in model.findall('joint')}
        arm_names = []
        link = a.link
        while link != chain.get('base_link'):
            joint = by_child[link]
            if joint.get('type') != 'fixed':
                arm_names.append(joint.get('name'))
            link = joint.find('parent').get('link')
        arm_names.reverse()
        print('MODEL', json.dumps({
            'name': model.get('name'), 'arm_joints': arm_names,
            'position_only_ik': params.values[2].bool_value,
            'use_sim_time': params.values[3].bool_value,
            'links_without_collision': [l.get('name') for l in
                                        model.findall('link') if
                                        l.find('visual') is not None and
                                        l.find('collision') is None],
        }))
        req = GetPlanningScene.Request()
        req.components.components = (
            PlanningSceneComponents.ROBOT_STATE |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
            PlanningSceneComponents.TRANSFORMS |
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        scene = self.call(GetPlanningScene, '/get_planning_scene', req).scene
        state = scene.robot_state
        print('SCENE', json.dumps(message_to_ordereddict(scene), default=str))
        print('FRAME_NOTE Gazebo world alignment is not established by TF '
              'names alone; compare the simulation model pose separately.')
        pose = self.fk(state)
        valid = self.validity(state)
        print('START', json.dumps({
            'midpoint': self.midpoint(pose), 'valid': valid.valid,
            'contacts': [(c.contact_body_1, c.contact_body_2)
                         for c in valid.contacts]}))
        if not valid.valid:
            raise RuntimeError('Current state invalid; stopping before IK')
        # Fixed-point correction handles the offset using achieved FK rotation.
        # It is bounded and deliberately does not claim exhaustive reachability.
        # Six displaced point targets cover the interior near the goal boundary.
        delta = a.radius * 0.8
        centers = [tuple(a.target)]
        for axis in range(3):
            for sign in (-1, 1):
                candidate = list(a.target)
                candidate[axis] += sign * delta
                centers.append(tuple(candidate))
        for index, center in enumerate(centers):
            seed = deepcopy(state)
            orientation = deepcopy(pose.orientation)
            for iteration in range(a.iterations):
                shift = rotate(orientation, a.offset)
                req = GetPositionIK.Request()
                ik = req.ik_request
                ik.group_name = a.group
                ik.ik_link_name = a.link
                ik.robot_state = seed
                ik.pose_stamped.header.frame_id = a.frame
                ik.pose_stamped.pose.orientation = orientation
                p = ik.pose_stamped.pose.position
                p.x, p.y, p.z = (v-d for v, d in zip(center, shift))
                ik.timeout.sec = 1
                # Isolate kinematics; validity below is mandatory before planning.
                ik.avoid_collisions = False
                result = self.call(GetPositionIK, '/compute_ik', req)
                row = {'candidate': index, 'iteration': iteration,
                       'link_target': [p.x, p.y, p.z],
                       'ik_code': result.error_code.val}
                if result.error_code.val != 1:
                    print('CANDIDATE', json.dumps(row))
                    break
                achieved = self.fk(result.solution)
                midpoint = self.midpoint(achieved)
                error = math.dist(midpoint, a.target)
                validity = self.validity(result.solution)
                row.update(midpoint=midpoint, midpoint_error=error,
                           valid=validity.valid,
                           contacts=[(c.contact_body_1, c.contact_body_2)
                                     for c in validity.contacts])
                print('CANDIDATE', json.dumps(row))
                if error <= a.radius and validity.valid:
                    if a.ik_only:
                        print('RESULT Valid midpoint candidate; no plan requested')
                        return 0
                    if self.plan(state, result.solution, arm_names):
                        return 0
                    break
                seed = result.solution
                orientation = achieved.orientation
        print('RESULT No plan found in bounded candidates. This does not '
              'prove the goal region unreachable. No motion was commanded.')
        return 2

    def plan(self, start, goal, names):
        """Request a joint-goal plan through the non-executing plan service."""
        req = GetMotionPlan.Request()
        motion = req.motion_plan_request
        motion.group_name = self.args.group
        motion.pipeline_id = 'ompl'
        motion.start_state = deepcopy(start)
        motion.start_state.is_diff = False
        motion.num_planning_attempts = 1
        motion.allowed_planning_time = 5.0
        motion.max_velocity_scaling_factor = 0.1
        motion.max_acceleration_scaling_factor = 0.1
        positions = dict(zip(goal.joint_state.name, goal.joint_state.position))
        constraints = Constraints()
        constraints.name = 'validated_pregrasp_joint_goal'
        for name in names:
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=positions[name],
                tolerance_above=0.0001, tolerance_below=0.0001, weight=1.0))
        motion.goal_constraints = [constraints]
        print('PLAN_REQUEST', json.dumps(message_to_ordereddict(req)))
        started = time.monotonic()
        result = self.call(GetMotionPlan, '/plan_kinematic_path', req,
                           timeout=15.0).motion_plan_response
        points = result.trajectory.joint_trajectory.points
        print('PLAN_RESULT', json.dumps({
            'code': result.error_code.val, 'message': result.error_code.message,
            'source': result.error_code.source, 'points': len(points),
            'reported_time': result.planning_time,
            'wall_time': time.monotonic()-started}))
        if result.error_code.val == 1 and points:
            print('RESULT Plan generated only. Grasp orientation and ground '
                  'clearance are not certified. Nothing executed.')
            return True
        return False


def main():
    """Run bounded diagnostics with explicit midpoint geometry."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', nargs=3, type=float,
                        default=[0.25, 0.15, 0.08])
    parser.add_argument('--offset', nargs=3, type=float,
                        default=[-0.010638, -0.075639, 0.013250])
    parser.add_argument('--radius', type=float, default=0.02,
                        help='Sphere radius in metres (not diameter)')
    parser.add_argument('--frame', default='world')
    parser.add_argument('--group', default='arm')
    parser.add_argument('--link', default='link_5')
    parser.add_argument('--iterations', type=int, default=4)
    parser.add_argument('--ik-only', action='store_true')
    args = parser.parse_args()
    if (not all(math.isfinite(x) for x in
                args.target + args.offset + [args.radius]) or
            args.radius <= 0 or not 1 <= args.iterations <= 8):
        parser.error('Use finite coordinates, positive radius, 1–8 iterations')
    rclpy.init()
    node = Diagnostics(args)
    try:
        return node.run()
    except (RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
