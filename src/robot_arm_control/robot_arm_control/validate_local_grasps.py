#!/usr/bin/env python3
"""Validate sampled approaches and closure in an independent MoveIt scene.

Only read-only ROS services are used. Hypothetical cube placements, supports,
and fingertip contact permissions exist exclusively in this process. Passing
means sampled geometric checks passed, not force closure or a complete pick.
No trajectories are executed or published. Existing project files are not edited.
"""

import argparse
from copy import deepcopy
import importlib.util
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.serialization import serialize_message
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import GetPlanningScene, GetPositionFK
from shape_msgs.msg import SolidPrimitive
from moveit.core.robot_model import RobotModel
from moveit.core.planning_scene import PlanningScene
from moveit.core.collision_detection import CollisionRequest, CollisionResult


def vector(text):
    """Parse a URDF vector."""
    return np.array([float(x) for x in text.split()])


def rotation(axis, angle):
    """Rodrigues rotation about a unit axis."""
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle)*k + (1-math.cos(angle))*(k@k)


def origin(element):
    """Convert a URDF origin to a homogeneous transform."""
    result = np.eye(4)
    if element is not None:
        r, p, y = vector(element.get('rpy', '0 0 0'))
        result[:3, :3] = (rotation([0, 0, 1], y) @
                         rotation([0, 1, 0], p) @ rotation([1, 0, 0], r))
        result[:3, 3] = vector(element.get('xyz', '0 0 0'))
    return result


def pose_transform(pose):
    """Convert a unit-quaternion ROS pose to a transform."""
    q = pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    if not math.isclose(x*x+y*y+z*z+w*w, 1.0, abs_tol=1e-6):
        raise ValueError('Invalid object quaternion')
    result = np.eye(4)
    result[:3, :3] = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])
    result[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return result


def box_separation(a, half_a, b, half_b):
    """Signed OBB SAT separation: positive gap, negative overlap, in metres.

    This measures collision-box contact, not pressure or a physical grasp.
    """
    axes = [a[:3, i] for i in range(3)] + [b[:3, i] for i in range(3)]
    axes += [np.cross(a[:3, i], b[:3, j])
             for i in range(3) for j in range(3)]
    delta = b[:3, 3] - a[:3, 3]
    separations = []
    for axis in axes:
        norm = np.linalg.norm(axis)
        if norm < 1e-9:
            continue
        axis = axis/norm
        radius_a = np.sum(half_a*np.abs(a[:3, :3].T@axis))
        radius_b = np.sum(half_b*np.abs(b[:3, :3].T@axis))
        separations.append(abs(delta@axis)-radius_a-radius_b)
    return float(max(separations))


class Kinematics:
    """Bounded task-space solves using the exact active URDF chain."""

    def __init__(self, model, start):
        self.model = model
        self.names = [f'joint_{i}' for i in range(1, 6)]
        self.start = dict(zip(start.joint_state.name, start.joint_state.position))
        self.parents = {j.find('child').get('link'): j
                        for j in model.findall('joint')}
        self.chain = []
        link = 'grasp_contact'
        while link != 'world':
            joint = self.parents[link]
            self.chain.insert(0, joint)
            link = joint.find('parent').get('link')
        self.prepared = [(j, origin(j.find('origin'))) for j in self.chain]
        limits = np.array([
            [float(model.find(f"joint[@name='{n}']/limit").get(k))
             for k in ('lower', 'upper')] for n in self.names])
        self.low, self.high = limits.T

    def fk(self, q, include_closing=False):
        """Return contact position, approach direction, and their Jacobians."""
        t = np.eye(4)
        axes, centers = [], []
        for joint, base in self.prepared:
            t = t@base
            if joint.get('type') != 'fixed':
                axis = vector(joint.find('axis').get('xyz'))
                axes.append(t[:3, :3]@axis)
                centers.append(t[:3, 3].copy())
                change = np.eye(4)
                change[:3, :3] = rotation(
                    axis, q[self.names.index(joint.get('name'))])
                t = t@change
        p, d = t[:3, 3], -t[:3, 1]
        jp = np.column_stack([np.cross(a, p-c)
                              for a, c in zip(axes, centers)])
        jd = np.column_stack([np.cross(a, d) for a in axes])
        if include_closing:
            closing = t[:3, 0]
            jclosing = np.column_stack([np.cross(a, closing) for a in axes])
            return p, d, jp, jd, closing, jclosing
        return p, d, jp, jd

    def solve(self, target, direction, seed, iterations, *, closing_axis=None):
        """Solve position and the requested tool axis with projected damped steps."""
        def task(q):
            if closing_axis is not None:
                p, _, jp, _, closing, jc = self.fk(q, include_closing=True)
                return (np.r_[target-p, .10*(closing_axis-closing)],
                        np.vstack([jp, .10*jc]))
            if direction is None:
                p, _, jp, _, closing, jc = self.fk(q, include_closing=True)
                # Four scalar constraints leave one arm degree of freedom.
                return np.r_[target-p, -.2*closing[2]], np.vstack([jp, .2*jc[2]])
            p, d, jp, jd = self.fk(q)
            return (np.r_[target-p, .2*(direction-d)],
                    np.vstack([jp, .2*jd]))
        q = np.clip(seed, self.low, self.high)
        for _ in range(iterations):
            error, jac = task(q)
            cost = error@error
            if cost < 1e-16:
                break
            improved = False
            for damping in (1e-6, 1e-4, .01):
                free = np.ones(5, dtype=bool)
                for _ in range(6):
                    step = np.zeros(5)
                    if not any(free):
                        break
                    j = jac[:, free]
                    step[free] = np.linalg.solve(
                        j.T@j+damping*np.eye(sum(free)), j.T@error)
                    outward = (((q <= self.low+1e-9) & (step < 0)) |
                               ((q >= self.high-1e-9) & (step > 0)))
                    if not any(outward & free):
                        break
                    free[outward] = False
                step *= min(1., .2/max(np.max(np.abs(step)), 1e-12))
                for alpha in (1., .5, .25, .1):
                    trial = np.clip(q+alpha*step, self.low, self.high)
                    new_error, _ = task(trial)
                    if new_error@new_error < cost-1e-16:
                        q, improved = trial, True
                        break
                if improved:
                    break
            if not improved:
                break
        return q

    def transforms(self, values):
        """Compute link transforms for a full hypothetical robot state."""
        result = {'world': np.eye(4)}
        pending = list(self.model.findall('joint'))
        while pending:
            progress = False
            for joint in pending[:]:
                parent = joint.find('parent').get('link')
                if parent not in result:
                    continue
                t = result[parent]@origin(joint.find('origin'))
                if joint.get('type') != 'fixed':
                    change = np.eye(4)
                    change[:3, :3] = rotation(
                        vector(joint.find('axis').get('xyz')),
                        values[joint.get('name')])
                    t = t@change
                result[joint.find('child').get('link')] = t
                pending.remove(joint)
                progress = True
            if not progress:
                raise RuntimeError('Disconnected robot model')
        return result


class Validator(Node):
    """Read the live system; mutate only independent local scene instances."""

    def __init__(self, args):
        super().__init__('validate_local_grasps')
        self.args = args

    def call(self, service_type, name, request):
        client = self.create_client(service_type, name)
        try:
            if not client.wait_for_service(timeout_sec=5.):
                raise RuntimeError(f'Service unavailable: {name}')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.)
            if not future.done() or future.result() is None:
                raise RuntimeError(f'Service failed: {name}')
            return future.result()
        finally:
            self.destroy_client(client)

    def snapshot(self):
        request = GetPlanningScene.Request()
        request.components.components = 1023
        return self.call(GetPlanningScene, '/get_planning_scene', request).scene

    def state(self, q, openness):
        state = deepcopy(self.saved.robot_state)
        values = dict(zip(self.kin.names, q))
        values.update(self.fourbar.joint_positions(openness))
        for i, name in enumerate(state.joint_state.name):
            if name in values:
                state.joint_state.position[i] = float(values[name])
        return state

    def collides(self, local, state):
        local.set_current_state(state)
        request, result = CollisionRequest(), CollisionResult()
        # Contact detail bindings are unavailable in this installed MoveIt build.
        request.contacts = False
        local.check_collision(request, result)
        return result.collision

    def local_scene(self, center, width):
        local = PlanningScene(self.robot)
        for obj in self.saved.world.collision_objects:
            obj = deepcopy(obj)
            if obj.id == 'pick_cube_01':
                # Cube local geometry was checked to be identity-centered.
                obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = (
                    float(v) for v in center)
                self.cube = obj
            local.apply_collision_object(obj)
        if width:
            height = center[2]-.01
            if height <= 0:
                raise ValueError('A raised support needs cube center z > 0.01')
            obj = CollisionObject()
            obj.id = 'validator_hypothetical_support'
            obj.header.frame_id = 'world'
            obj.pose.position.x, obj.pose.position.y = map(float, center[:2])
            obj.pose.position.z = float(height/2)
            obj.pose.orientation.w = 1.
            box = SolidPrimitive()
            box.type, box.dimensions = SolidPrimitive.BOX, [width, width, height]
            obj.primitives, obj.primitive_poses = [box], [Pose()]
            obj.primitive_poses[0].orientation.w = 1.
            local.apply_collision_object(obj)
        acm = self.saved.allowed_collision_matrix
        for i, a in enumerate(acm.entry_names):
            for j, b in enumerate(acm.entry_names):
                local.allowed_collision_matrix.set_entry(
                    a, b, bool(acm.entry_values[i].enabled[j]))
        return local

    def errors(self, q, target, direction):
        if direction is None:
            p, _, _, _, closing, _ = self.kin.fk(q, include_closing=True)
            return (float(np.linalg.norm(p-target)),
                    math.degrees(math.asin(float(np.clip(abs(closing[2]), 0., 1.)))))
        p, d, _, _ = self.kin.fk(q)
        return (float(np.linalg.norm(p-target)),
                math.degrees(math.acos(float(np.clip(d@direction, -1., 1.)))))

    def finger_gaps(self, state):
        values = dict(zip(state.joint_state.name, state.joint_state.position))
        transforms = self.kin.transforms(values)
        cube = pose_transform(self.cube.pose) @ pose_transform(
            self.cube.primitive_poses[0])
        gaps = []
        for name in ('finger_1', 'finger_2'):
            col = self.xml.find(f"link[@name='{name}']/collision")
            box = transforms[name]@origin(col.find('origin'))
            half = vector(col.find('geometry/box').get('size'))/2
            gaps.append(box_separation(box, half, cube, np.ones(3)*.01))
        return gaps

    def candidate(self, local, center, direction, seeds):
        a = self.args
        solutions = [self.kin.solve(center, direction, s, a.iterations)
                     for s in seeds]
        q = min(solutions, key=lambda q: self.errors(q, center, direction)[0]**2 +
                (.2*math.radians(self.errors(q, center, direction)[1]))**2)
        pe, angle = self.errors(q, center, direction)
        row = {'position_error_m': pe, 'orientation_error_deg': angle,
               'orientation_condition': ('horizontal_closing_axis' if direction is None
                                         else 'fixed_approach_direction')}
        if pe > a.position_tolerance or angle > a.angle_tolerance:
            return dict(row, status='grasp_ik_rejected')
        # Independent MoveIt FK verification of the numerical contact transform.
        goal = self.state(q, 1.)
        local.set_current_state(goal)
        actual = local.current_state.get_pose('grasp_contact').position
        if np.linalg.norm(self.kin.fk(q)[0]-[actual.x, actual.y, actual.z]) > 1e-8:
            raise RuntimeError('Numerical FK differs from MoveIt FK')
        if self.collides(local, goal):
            return dict(row, status='open_grasp_collision')
        approach_direction = self.kin.fk(q)[1] if direction is None else direction
        row['actual_approach_from_down_deg'] = math.degrees(math.acos(
            float(np.clip(-self.kin.fk(q)[1][2], -1., 1.))))
        pre = center-approach_direction*a.retreat
        preq = self.kin.solve(pre, direction, q, a.iterations)
        pe, angle = self.errors(preq, pre, direction)
        if pe > a.position_tolerance or angle > a.angle_tolerance:
            return dict(row, status='pregrasp_ik_rejected',
                        pregrasp_error_m=pe, pregrasp_angle_error_deg=angle)
        # Solve successive Cartesian approach points, checking every sample.
        arm = preq
        count = max(2, math.ceil(a.retreat/a.approach_step)+1)
        for i, fraction in enumerate(np.linspace(0., 1., count)):
            target = pre+(center-pre)*fraction
            previous = arm.copy()
            arm = self.kin.solve(target, direction, previous, a.iterations)
            pe, angle = self.errors(arm, target, direction)
            if np.max(np.abs(arm-previous)) > .15:
                return dict(row, status='approach_joint_jump', sample=i)
            if (pe > a.position_tolerance or angle > a.angle_tolerance or
                    self.collides(local, self.state(arm, 1.))):
                return dict(row, status='approach_rejected', sample=i)
        # During closure, only finger/cube contact is permitted locally. Every
        # other robot/cube, robot/support and self collision remains enabled.
        for finger in ('finger_1', 'finger_2'):
            local.allowed_collision_matrix.set_entry(
                finger, 'pick_cube_01', True)
        try:
            for openness in np.linspace(1., 0., a.closure_samples):
                state = self.state(arm, float(openness))
                if self.collides(local, state):
                    return dict(row, status='closure_environment_or_self_collision',
                                openness=float(openness))
                gaps = self.finger_gaps(state)
                if min(gaps) < -a.max_overlap:
                    return dict(row, status='excessive_finger_cube_overlap',
                                openness=float(openness), gaps_m=gaps)
                if max(gaps) <= a.contact_tolerance:
                    return dict(row, status='sampled_geometric_candidate',
                                closure_openness=float(openness), gaps_m=gaps,
                                arm_joints=arm.tolist(),
                                pregrasp_joints=preq.tolist())
            return dict(row, status='no_bilateral_box_contact')
        finally:
            # Do not leak even local diagnostic contact permissions to candidates.
            for finger in ('finger_1', 'finger_2'):
                local.allowed_collision_matrix.set_entry(
                    finger, 'pick_cube_01', False)

    def run(self):
        request = GetParameters.Request()
        request.names = ['robot_description', 'robot_description_semantic']
        params = self.call(GetParameters, '/move_group/get_parameters', request)
        self.xml = ET.fromstring(params.values[0].string_value)
        def signature(element):
            return (element.tag, dict(element.attrib),
                    tuple(signature(c) for c in element))
        for path, value in zip((self.args.urdf, self.args.srdf), params.values):
            if signature(ET.parse(path).getroot()) != signature(
                    ET.fromstring(value.string_value)):
                raise RuntimeError(f'File differs from active model: {path}')
        self.saved = self.snapshot()
        if (self.saved.robot_state.attached_collision_objects or
                self.saved.world.octomap.octomap.data or
                self.saved.allowed_collision_matrix.default_entry_names or
                any(p.padding != 0 for p in self.saved.link_padding) or
                any(s.scale != 1 for s in self.saved.link_scale)):
            raise RuntimeError('Unsupported attachments, octomap, default ACM '
                               'or custom padding/scaling; refusing an incomplete copy')
        for obj in self.saved.world.collision_objects:
            if obj.header.frame_id != 'world':
                raise RuntimeError('Local copy currently requires world-frame objects')
        cube = next(o for o in self.saved.world.collision_objects
                    if o.id == 'pick_cube_01')
        if (len(cube.primitives) != 1 or len(cube.primitive_poses) != 1 or
                cube.primitives[0].type != SolidPrimitive.BOX or
                not np.allclose(cube.primitives[0].dimensions, [.02]*3) or
                not np.allclose(pose_transform(cube.primitive_poses[0]), np.eye(4))):
            raise RuntimeError('Expected one identity-centered 20 mm cube')
        if 'ground_plane' not in {o.id for o in self.saved.world.collision_objects}:
            raise RuntimeError('Ground missing from live scene')
        acm = self.saved.allowed_collision_matrix
        if 'pick_cube_01' in acm.entry_names:
            index = list(acm.entry_names).index('pick_cube_01')
            if any(acm.entry_values[index].enabled):
                raise RuntimeError('Cube collision exemptions already exist; '
                                   'refusing weakened grasp checks')
        self.kin = Kinematics(self.xml, self.saved.robot_state)
        self.robot = RobotModel(str(self.args.urdf), str(self.args.srdf))
        spec = importlib.util.spec_from_file_location('gripper_fourbar',
                                                     self.args.fourbar)
        self.fourbar = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.fourbar)
        current = np.array([self.kin.start[n] for n in self.kin.names])
        request = GetPositionFK.Request()
        request.header.frame_id = 'world'
        request.fk_link_names = ['grasp_contact']
        request.robot_state = self.saved.robot_state
        response = self.call(GetPositionFK, '/compute_fk', request)
        if response.error_code.val != 1:
            raise RuntimeError('Active MoveIt FK failed')
        p = response.pose_stamped[0].pose.position
        if np.linalg.norm(self.kin.fk(current)[0]-[p.x, p.y, p.z]) > 1e-8:
            raise RuntimeError('Active and numerical FK disagree')
        p = cube.pose.position
        layouts = [('current', np.array([p.x, p.y, p.z]), 0.)]
        for i, (x, y, z, width) in enumerate(self.args.candidate):
            layouts.append((f'hypothetical_{i}', np.array([x, y, z]), width))
        rows = []
        for label, center, width in layouts:
            local = self.local_scene(center, width)
            radial = np.array([center[0], center[1], 0.])
            if np.linalg.norm(radial) < 1e-6:
                raise ValueError('Cube cannot be on the robot world axis')
            radial /= np.linalg.norm(radial)
            for degrees in (0., 30., 60., 90., None):
                direction = None
                if degrees is not None:
                    theta = math.radians(degrees)
                    direction = radial*math.sin(theta)+np.array([0, 0, -math.cos(theta)])
                row = self.candidate(local, center, direction,
                                     [current, np.zeros(5)])
                row.update(layout=label, cube_center=center.tolist(),
                           support_width_m=width, approach_from_down_deg=degrees)
                rows.append(row)
                print(json.dumps(row), flush=True)
        after = self.snapshot()
        def geometry(scene):
            return {o.id: serialize_message(o)
                    for o in scene.world.collision_objects}
        if (geometry(after) != geometry(self.saved) or
                after.allowed_collision_matrix != self.saved.allowed_collision_matrix or
                after.robot_state.attached_collision_objects !=
                self.saved.robot_state.attached_collision_objects):
            raise RuntimeError('Live scene changed during analysis; report is stale')
        report = {
            'candidates': rows, 'live_scene_unchanged': True,
            'limits': 'Bounded IK and discrete geometric samples; no transit '
            'plan, force closure, friction, dynamics, lift or physical calibration verified.',
            'settings': {'position_tolerance_m': self.args.position_tolerance,
                         'angle_tolerance_deg': self.args.angle_tolerance,
                         'approach_step_m': self.args.approach_step,
                         'closure_samples': self.args.closure_samples,
                         'contact_tolerance_m': self.args.contact_tolerance,
                         'max_box_overlap_m': self.args.max_overlap},
        }
        if self.args.output:
            self.args.output.write_text(json.dumps(report, indent=2)+'\n')
        passed = sum(r['status'] == 'sampled_geometric_candidate' for r in rows)
        print(f'Checked {len(rows)} candidates; {passed} passed sampled geometry. '
              'Live scene verified unchanged. No motion commanded.')
        return 0 if passed else 2


def main():
    """Run from the existing workspace; explicit layouts remain local only."""
    src = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, default=src/
                        'six_dof_robot_description/urdf/robot_fourbar_moveit.urdf')
    parser.add_argument('--srdf', type=Path, default=src/
                        'six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf')
    parser.add_argument('--fourbar', type=Path, default=src/
                        'six_dof_robot_description/scripts/gripper_fourbar.py')
    parser.add_argument('--candidate', nargs=4, type=float, action='append',
                        default=[], metavar=('X', 'Y', 'Z', 'SUPPORT_WIDTH'),
                        help='Additional hypothetical local cube/support layout')
    parser.add_argument('--output', type=Path, help='Write a JSON analysis report')
    parser.add_argument('--iterations', type=int, default=180)
    parser.add_argument('--position-tolerance', type=float, default=.001)
    parser.add_argument('--angle-tolerance', type=float, default=5.)
    parser.add_argument('--retreat', type=float, default=.04)
    parser.add_argument('--approach-step', type=float, default=.002)
    parser.add_argument('--closure-samples', type=int, default=51)
    parser.add_argument('--contact-tolerance', type=float, default=.0002)
    parser.add_argument('--max-overlap', type=float, default=.001)
    args = parser.parse_args()
    numbers = [args.position_tolerance, args.angle_tolerance, args.retreat,
               args.approach_step, args.contact_tolerance, args.max_overlap]
    if (not all(math.isfinite(x) and x > 0 for x in numbers) or
            not 1 <= args.iterations <= 500 or
            not 3 <= args.closure_samples <= 501):
        parser.error('Use positive finite tolerances and bounded sample counts')
    for layout in args.candidate:
        if (not all(math.isfinite(v) for v in layout) or layout[3] <= 0 or
                layout[2] <= .01):
            parser.error('Hypothetical layouts need z > 0.01 and positive support width')
    rclpy.init()
    node = Validator(args)
    try:
        return node.run()
    except (RuntimeError, ValueError, OSError, StopIteration, ET.ParseError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
