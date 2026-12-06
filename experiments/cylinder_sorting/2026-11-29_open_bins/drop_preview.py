"""Plan a constant-height carry and an in-place opening in a private scene."""

import argparse
from copy import deepcopy
import json
from itertools import chain
import math
import time
import multiprocessing as mp
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / '2026-11-27_plan_only'), str(HERE.parents[2] / 'scripts')]
import bin_geometry as bins
import cylinder_preview as c
import sorting_layout as layout

P = c.P
BIN = 'sorting_preview_bin'
VERTICAL = np.array([0., 0., 1.])
PICKUP_CAP = math.radians(42.)


class CylinderIK:
    """Differentiate the attachment frame using the existing robot kinematics."""

    def __init__(self, kin, relation):
        self.low, self.high = kin.low, kin.high
        self.translation = relation[:3, 3]
        self.axis = relation[:3, 2]
        self.chain = []
        for joint, origin in kin.prepared:
            frame = (origin[:3, :3], origin[:3, 3])
            if joint.get('type') == 'fixed':
                self.chain.append((*frame, None))
                continue
            axis = P.vector(joint.find('axis').get('xyz'))
            x, y, z = axis
            skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
            circle = np.outer(axis, axis)
            self.chain.append((*frame, (kin.names.index(joint.get('name')), axis,
                                        skew, circle, np.eye(3)-circle)))

    def fk(self, q):
        rotation = np.eye(3)
        origin = np.zeros(3)
        axes = np.empty((5, 3))
        centers = np.empty((5, 3))
        for fixed_rotation, fixed_translation, joint in self.chain:
            origin += rotation @ fixed_translation
            rotation = rotation @ fixed_rotation
            if joint is None:
                continue
            index, axis, skew, circle, sine_complement = joint
            angle = q[index]
            axes[index] = rotation @ axis
            centers[index] = origin
            rotation = rotation @ (circle + math.cos(angle)*sine_complement + math.sin(angle)*skew)
        center = origin + rotation @ self.translation
        axis = rotation @ self.axis
        point_jacobian = np.cross(axes, center-centers).T
        axis_jacobian = np.cross(axes, axis).T
        return center, axis, point_jacobian, axis_jacobian

    def solve(self, position, seed, axis=VERTICAL, iterations=52):
        return c.held.Kinematics.solve(self, position, axis, seed, iterations)


def cylinder_bottom(position, axis):
    z = float(np.clip(axis[2], -1., 1.))
    return position[2] - c.HEIGHT/2 * abs(z) - c.RADIUS * math.sqrt(1.-z*z)


def tilted_degrees(axis):
    return math.degrees(math.acos(float(np.clip(axis[2], -1., 1.))))


class ContactCheck(c.Check):
    """Report contact names without relaxing the existing collision checks."""

    def __call__(self, state):
        from moveit.core.collision_detection import CollisionRequest, CollisionResult
        try:
            super().__call__(state)
        except c.Rejected as error:
            request = CollisionRequest()
            request.contacts = True
            request.max_contacts = 20
            result = CollisionResult()
            self.local.check_collision(request, result)
            try:
                contacts = ', '.join(f'{a} / {b}' for a, b in sorted(result.contacts))
            except TypeError:
                contacts = ''
            raise c.Rejected(f'collision ({contacts})' if contacts else 'collision') from error


class Preview:
    def __init__(self, node, cylinder_id=c.CYLINDER, *, distance=True):
        self.node = node
        self.cylinder_id = cylinder_id
        self.distance = distance
        self.live = self.verify_live()
        self.seed, self.jaw = P.load_pick_inputs()
        self.initial = P.state_at(self.live.robot_state, c.reset.INITIAL, self.jaw(1.))
        if not hasattr(node, '_pickup_model_cache'):
            node._pickup_model_cache = {}
        self.model, self.kin = c.held.load_models(node.call, self.initial, model_cache=node._pickup_model_cache)
        self.geometry = c.Geometry(self.kin, self.initial, self.seed, self.jaw)
        xyz, size, yaw = layout.table_box(layout.load())
        self.table = c.shape(c.TABLE, xyz, c.SolidPrimitive.BOX, size, yaw)
        self.table_outline = bins.rectangle(xyz, size, yaw)
        names = {obj.id for obj in self.live.world.collision_objects}
        self.replaced = {c.TABLE, self.cylinder_id, *(name for name in names if name.startswith('sorting_bin_'))}
        if c.TABLE not in names:
            self.replaced.add(c.DEST)
        self.world = c.scene_with(self.live, self.table, omit=self.replaced)
        self.world.robot_state = self.initial

    def verify_live(self):
        c.memory_check()
        live = self.node.scene()
        if hasattr(self, 'live'):
            names = P.ARM + P.GRIPPER
            a, b = (P.joint_values(scene.robot_state) for scene in (self.live, live))
            if (self.live.world != live.world or
                    self.live.allowed_collision_matrix != live.allowed_collision_matrix or
                    max(abs(a[n]-b[n]) for n in names) > .001):
                raise c.InfrastructureError('The shared scene or robot joints changed during the private sweep')
        return live

    def pickup(self, x, y, extra_objects=(), *, lazy_candidates=False):
        target = c.cylinder(x, y)
        target.id = self.cylinder_id
        center = np.array((x, y, .050))
        natural = math.atan2(y, x) - math.radians(65.)
        angle = math.radians(41.96)
        preferred = np.array([math.cos(natural), math.sin(natural), 0.])
        q = self.kin.solve(center, None, self.seed, 75, closing_axis=preferred)
        candidates = iter([(0., True, natural, preferred, q)])
        others = (self.geometry.candidates(center, natural, angle, near_first=True) if lazy_candidates
                  else list(self.geometry.candidates(center, natural, angle)))
        scene = c.scene_with(self.live, self.table, target, *extra_objects, omit=self.replaced)
        scene.robot_state = self.initial
        added = (self.table, target, *extra_objects)
        removed = {c.held.CUBE_ID, c.held.SUPPORT_ID} | self.replaced
        removed &= {obj.id for obj in self.live.world.collision_objects}
        removed -= {obj.id for obj in added}
        self.node.private_world = [
            c.CollisionObject(id=name, operation=c.CollisionObject.REMOVE)
            for name in sorted(removed)]
        self.node.private_world.extend(added)
        reasons = []
        for nominal in chain(candidates, others):
            if not nominal[1] or nominal[0] > .00015:
                continue
            try:
                balance = self.geometry.balance(center, nominal, angle)
            except ValueError as error:
                reasons.append(str(error))
                continue
            try:
                result = c.task_pick(self.node, scene, self.model, self.geometry, target, balance)
            except c.Rejected as error:
                reasons.append(str(error))
            else:
                attached = result['attached']
                start = np.asarray(result['lifts'][-1].points[-1].positions)
                state = P.state_at(self.initial, start, self.jaw(balance['close']))
                state.attached_collision_objects = [attached]
                ik = CylinderIK(self.kin, P.pose_transform(attached.object.pose))
                return ik, start, state, result, balance
        raise c.Rejected('Pickup preview failed: ' + ' | '.join(dict.fromkeys(reasons)))

    def carry(self, world, ik, start, state, target, target_axis, endpoint, routes):
        _, start_axis, *_ = ik.fk(start)
        problems = []
        for route in routes:
            knots = [start]
            track = ContactCheck(P.local_scene(world, self.model), distance=self.distance)
            lowest = math.inf
            length = sum(np.linalg.norm(b-a) for a, b in zip(route, route[1:]))
            travelled = 0.
            try:
                for a, b in zip(route, route[1:]):
                    n = max(2, math.ceil(np.linalg.norm(b-a) / .004))
                    for position in np.linspace(a, b, n+1)[1:]:
                        travelled += np.linalg.norm(b-a)/n
                        blend = min(1., travelled / length)
                        axis = (1.-blend)*start_axis + blend*target_axis
                        axis /= np.linalg.norm(axis)
                        started = time.monotonic()
                        q = ik.solve(position, knots[-1], axis, iterations=30)
                        if hasattr(self.node, 'timing'):
                            self.node.timing('carry waypoint IK', started)
                        actual, actual_axis, *_ = ik.fk(q)
                        if (np.linalg.norm(actual-position) > .00015 or actual_axis @ axis < .99985
                                or max(abs(q-knots[-1])) > .12):
                            raise c.Rejected('Constant-height carry IK missed a waypoint or changed branches')
                        track(P.state_at(state, q))
                        knots.append(q)
                if max(abs(knots[-1]-endpoint)) > .015:
                    raise c.Rejected('Carry IK reached a different release branch')
                # Validate the actual endpoint reached by continuous IK.
                duration = max(5., length/.012)
                path = P.timed_path(knots, P.ARM, duration)
                def inspect(q):
                    nonlocal lowest
                    actual, axis, *_ = ik.fk(q)
                    if abs(actual[2]-target[2]) > .00025:
                        raise c.Rejected('Timed carry departs from lift height by more than 0.25 mm')
                    lowest = min(lowest, cylinder_bottom(actual, axis))
                    track(P.state_at(state, q))
                P.replay(path, inspect, .50, 1.)
            except (c.Rejected, RuntimeError) as error:
                problems.append(str(error))
                continue
            return path, knots[-1], track.millimetres(), lowest
        raise c.Rejected(' | '.join(dict.fromkeys(problems)))

    def check_prepared_carry(self, scene, ik, start, path, planned, destination):
        """Recheck a planned route using fresh joints, the measured grasp and the live scene."""
        if max(abs(start - path.points[0].positions)) > .002:
            raise c.Rejected('Measured carry start differs from prepared trajectory')
        track = ContactCheck(P.local_scene(scene, self.model), distance=self.distance)
        initial_height = ik.fk(start)[0][2]
        lowest = math.inf

        def inspect(q):
            nonlocal lowest
            center, axis, *_ = ik.fk(q)
            if abs(center[2] - initial_height) > .00025:
                raise c.Rejected('Prepared carry departs from measured lift height')
            lowest = min(lowest, cylinder_bottom(center, axis))
            track(P.state_at(scene.robot_state, q))

        # Include the controller's small move to the checked first point.
        for q in np.linspace(start, path.points[0].positions, 7):
            inspect(q)
        P.replay(path, inspect, .50, 1.)
        end = path.points[-1].positions
        center, axis, *_ = ik.fk(end)
        bottom = cylinder_bottom(center, axis)
        offset = np.linalg.norm(center[:2] - destination.xyz[:2])
        if (offset > .010 or not bins.RIM + .005 <= bottom <= destination.floor_z_m + .040
                or axis @ np.asarray(planned['release_axis']) < math.cos(math.radians(1.))):
            raise c.Rejected('Prepared release misses measured bin, height or axis tolerances')
        opening = self.opening(scene, scene.robot_state, end)
        return dict(full_preview=True, prepared=True, reason="", release_offset_mm=1000*offset,
                    minimum_carry_clearance_mm=track.millimetres(),
                    minimum_carry_cylinder_bottom_mm=1000*lowest,
                    minimum_opening_clearance_mm=opening)

    def opening(self, world, state, q):
        # Test the gripper opening with the cylinder fixed at the initial
        # release pose. Allowed contact is restricted to the two pad links.
        opened = ContactCheck(P.local_scene(world, self.model), distance=self.distance)
        grip = P.joint_values(state)
        target = self.jaw(1.)
        path = P.timed_path([[grip[n] for n in P.GRIPPER], [target[n] for n in P.GRIPPER]],
                            P.GRIPPER, 4.)
        P.replay(path, lambda g: opened(P.state_at(state, q, dict(zip(P.GRIPPER, g, strict=True)))),
                 .50, 1.)
        return opened.millimetres()

    def evaluate(self, location, pickup, extra_objects=(), yaw=0., *, placement=None):
        radius, azimuth, x, y = location
        row = dict(radius_mm=radius, azimuth_deg=azimuth, x_m=x, y_m=y, ik_result=False,
                   cap_only=False, full_preview=False, bin_yaw_deg=math.degrees(yaw))
        outline = (placement.outline if placement else
                   bins.rectangle((x, y), (bins.OUTER, bins.OUTER), yaw))
        table_gap = bins.planar_gap(self.table_outline, outline)
        row['bin_table_gap_mm'] = 1000 * table_gap
        ik, start, state, _, _ = pickup
        source, source_axis, *_ = ik.fk(start)
        row['carry_center_z_mm'] = 1000 * source[2]
        fixture = bins.collision_object(BIN, (x, y))
        fixture.pose.orientation.z = math.sin(yaw / 2)
        fixture.pose.orientation.w = math.cos(yaw / 2)
        world = deepcopy(self.world)
        world.world.collision_objects.extend(extra_objects or (fixture,))
        world.robot_state = state
        if table_gap > 0. and placement is None:
            row['saved_start_arm_clearance_lower_bound_mm'] = 1000*bins.saved_arm_clearance(
                P, self.model, self.live, self.initial, (x, y), yaw)
        endpoint_scene = P.local_scene(world, self.model)
        best = None
        reasons = []
        viable_j2 = []
        tried = []
        center_target = np.array([x, y, source[2]])
        # Keep the lift's natural tilt first. Try upright and alternate
        # inclinations if the inherited grasp approach collides.
        axes = [source_axis, VERTICAL]
        for tilt in (10., 20., 30.):
            t = math.radians(tilt)
            for angle in (180, 150, 120, 90, 210, 60, 240, 30, 270, 0, 300, 330):
                a = math.radians(angle)
                axes.append(np.array([math.cos(a)*math.sin(t), math.sin(a)*math.sin(t), math.cos(t)]))
        inward = np.array([-x, -y]) / math.hypot(x, y)
        tangent = np.array([-inward[1], inward[0]])
        near_offsets = [(0., 0.), *( .0098*d for d in
                         (inward, (inward+tangent)/math.sqrt(2), (inward-tangent)/math.sqrt(2))),
                        .0098*tangent, -.0098*tangent]
        offset_axes = axes[:2] + [axis for axis in axes[2:] if axis[0] < -0.08]
        targets = [(center_target + [dx, dy, 0.], axis)
                   for index, (dx, dy) in enumerate(near_offsets)
                   for axis in (axes if index == 0 else offset_axes)]
        if placement is not None:
            targets = [(center_target, axis) for axis in axes]
        if table_gap <= 0.:
            # The fixture rules already reject this site. Still record
            # whether centered IK at the inherited or upright axis exists.
            targets = [(center_target, axis) for axis in axes[:2]]

        def metrics(residual, center, axis, target, q):
            bottom = cylinder_bottom(center, axis)
            return dict(ik_residual_mm=1000*residual, release_tilt_deg=tilted_degrees(axis),
                        joint_2_deg=math.degrees(q[1]), target_x_m=target[0], target_y_m=target[1],
                        cylinder_bottom_above_rim_mm=1000*(bottom-bins.RIM),
                        drop_mm=1000*(bottom-bins.FLOOR),
                        release_offset_mm=1000*np.linalg.norm(center[:2]-[x,y]))

        for target, direction in targets:
            started = time.monotonic()
            q = ik.solve(target, start, direction, iterations=36)
            if hasattr(self.node, 'timing'):
                self.node.timing('release endpoint IK', started)
            center, axis, *_ = ik.fk(q)
            residual = float(np.linalg.norm(center-target))
            axis_error = math.degrees(math.acos(float(np.clip(axis @ direction, -1., 1.))))
            diagnostic = residual, axis_error
            if best is None or diagnostic < best[0]:
                best = diagnostic, metrics(residual, center, axis, target, q)
            if residual > .00015 or axis_error > 1.:
                continue
            row['ik_result'] = True
            viable_j2.append(float(q[1]))
            if table_gap <= 0.:
                break
            if any(max(abs(q-old)) <= .0005 for old in tried):
                continue
            tried.append(q)
            current = metrics(residual, center, axis, target, q)
            if (current['cylinder_bottom_above_rim_mm'] < 5. or current['drop_mm'] > 40.
                    or current['release_offset_mm'] > 10.):
                reasons.append('Release missed the rim, drop-height or XY tolerance')
                continue
            endpoint_check = ContactCheck(endpoint_scene, distance=self.distance)
            try:
                endpoint_check(P.state_at(state, q))
            except c.Rejected as error:
                reasons.append('Endpoint: ' + str(error))
                continue
            row.update(current, endpoint_clearance_mm=endpoint_check.millimetres())
            routes = [[source, target]]
            delta = target - source
            length = np.linalg.norm(delta[:2])
            if length > .015:
                side = np.cross(VERTICAL, delta)/length * .020
                middle = (source+target)/2
                routes.extend(([source, middle+side, target], [source, middle-side, target]))
            try:
                path, end, clearance, lowest = self.carry(world, ik, start, state, target, direction, q, routes)
                center, axis, *_ = ik.fk(end)
                residual = np.linalg.norm(center-target)
                result = metrics(residual, center, axis, target, end)
                if (result['cylinder_bottom_above_rim_mm'] < 5. or result['drop_mm'] > 40.
                        or result['release_offset_mm'] > 10. or residual > .00015
                        or axis @ direction < math.cos(math.radians(1.))):
                    raise c.Rejected('Continuous carry endpoint missed release tolerances')
            except c.Rejected as error:
                reasons.append('Carry: ' + str(error))
                continue
            try:
                opening = self.opening(world, state, end)
                if placement is not None:
                    placement.check_release(center)
                    placement.check_return(self, world, end, center)
            except c.Rejected as error:
                reasons.append('Opening: ' + str(error))
                continue
            row.update(result, full_preview=True, reason='', failure_stage='',
                       release_exceeds_pickup_cap=bool(end[1] > PICKUP_CAP),
                       minimum_carry_clearance_mm=clearance, minimum_carry_cylinder_bottom_mm=1000*lowest,
                       minimum_opening_clearance_mm=opening, carry_duration_s=P.time_seconds(path.points[-1]),
                       release_axis=axis.tolist())
            return row, (path, end)

        if 'endpoint_clearance_mm' not in row:
            row.update(best[1])
        row['cap_only'] = bool(viable_j2 and all(q2 > PICKUP_CAP for q2 in viable_j2))
        if table_gap <= 0.:
            row.update(failure_stage='fixture collision', reason='Open-bin footprint intersects the pick table')
        elif not row['ik_result']:
            row.update(failure_stage='release IK', reason='No tested pose passed the 0.15 mm and 1 degree IK tolerances')
        else:
            row.update(failure_stage='carry or release validation', reason=' | '.join(dict.fromkeys(reasons)))
        return row, None


def worker_setup(source):
    global worker_preview, worker_pickup
    c.preview.rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    worker_preview = Preview(c.PlanNode())
    start, state, result, balance = source
    ik = CylinderIK(worker_preview.kin, P.pose_transform(result['attached'].object.pose))
    worker_pickup = (ik, start, state, result, balance)


def worker_evaluate(point):
    c.memory_check()
    return worker_preview.evaluate(point, worker_pickup)[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--polar', nargs=2, type=int)
    parser.add_argument('--workers', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--reuse-overlaps', type=Path,
                        help='Reuse rows rejected by footprint intersection before any carry check.')
    args = parser.parse_args()
    c.preview.rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = c.PlanNode()
    try:
        preview = Preview(node)
        source = next(p for p in c.points() if p[:2] == (155, 65))
        pickup = preview.pickup(*source[2:])
        rows = [json.loads(line) for line in args.output.read_text().splitlines()] if args.output.exists() else []
        seen = {(r['radius_mm'], r['azimuth_deg']) for r in rows}
        if args.reuse_overlaps:
            overlap_rows = [json.loads(line) for line in args.reuse_overlaps.read_text().splitlines()]
        else:
            overlap_rows = []
        with args.output.open('a', buffering=1) as stream:
            for row in overlap_rows:
                key = row['radius_mm'], row['azimuth_deg']
                if (row['failure_stage'] == 'fixture collision' and key not in seen and
                        (not args.polar or key == tuple(args.polar))):
                    print(json.dumps(row, allow_nan=False), file=stream)
                    seen.add(key)
        points = [point for point in c.points() if point[:2] not in seen
                  and (not args.polar or point[:2] == tuple(args.polar))]
        with args.output.open('a', buffering=1) as stream:
            def record(index, row):
                print(json.dumps(row, allow_nan=False), file=stream)
                if args.polar or index % 10 == 0 or row['full_preview']:
                    print(index, (row['radius_mm'], row['azimuth_deg']),
                          row['failure_stage'] or 'pass', flush=True)

            if args.workers == 1:
                for index, point in enumerate(points, 1):
                    c.memory_check()
                    if index % 12 == 1:
                        preview.verify_live()
                    record(index, preview.evaluate(point, pickup)[0])
            else:
                with mp.get_context('spawn').Pool(args.workers, initializer=worker_setup,
                                                   initargs=(pickup[1:],)) as pool:
                    pending = pool.imap_unordered(worker_evaluate, points)
                    for index in range(1, len(points)+1):
                        while True:
                            c.memory_check()
                            try:
                                row = pending.next(timeout=8.)
                            except mp.TimeoutError:
                                preview.verify_live()
                            else:
                                break
                        record(index, row)
                        if index % 12 == 1:
                            preview.verify_live()
        preview.verify_live()
    finally:
        node.destroy_node()
        c.preview.rclpy.shutdown()


if __name__ == '__main__':
    main()
