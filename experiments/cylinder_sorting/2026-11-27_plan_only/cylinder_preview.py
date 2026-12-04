"""Private, plan-only previews for the upright sorting cylinder."""

from copy import deepcopy
import math
from itertools import product
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np

SWEEP_ROOT = Path(__file__).resolve().parents[2] / 'yaw_sweep'
sys.path.insert(0, str(SWEEP_ROOT))
import preview
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, MotionPlanResponse
from rclpy.serialization import deserialize_message
from robot_arm_control import reset_pick_start as reset, run_saved_pick as saved
from shape_msgs.msg import SolidPrimitive

P, held = preview.p, preview.held
HERE = Path(__file__).resolve().parent
CYLINDER = 'sorting_cylinder'
TABLE = 'sorting_pick_table'
DEST = 'place_cube_support_01'
RADIUS = .010
HEIGHT = .020
TOP = .040
AZIMUTHS = range(15, 121, 5)
RADII_MM = range(100, 211, 5)
BASKET_SIZE = (.060, .060, .040)
TABLE_ANGLE = math.radians(67.5)


def points():
    for radius in RADII_MM:
        for azimuth in AZIMUTHS:
            t = math.radians(azimuth)
            yield radius, azimuth, .001 * radius * math.cos(t), .001 * radius * math.sin(t)


def memory_check():
    available = next(int(s.split()[1]) for s in Path('/proc/meminfo').read_text().splitlines()
                     if s.startswith('MemAvailable:'))
    if available < 1024**2:
        raise RuntimeError(f'Available memory below 1 GiB ({available / 1024:.0f} MiB)')
    return available


class PlanNode(reset.ResetPickStart):
    """Reject every action except MoveGroup plan-only goals."""

    def __init__(self):
        super().__init__('cylinder_sorting_preview')
        self.private_world = []

    def action(self, action_type, name, goal, timeout=60.):
        memory_check()
        if action_type is not MoveGroup or name != '/move_action' or not goal.planning_options.plan_only:
            raise RuntimeError('Only private MoveGroup plan-only actions are permitted')
        diff = goal.planning_options.planning_scene_diff
        additions = set(o.id for o in diff.world.collision_objects)
        diff.world.collision_objects = ([deepcopy(o) for o in self.private_world if o.id not in additions]
                                        + list(diff.world.collision_objects))
        result = super().action(action_type, name, goal, timeout)
        if result.result.executed_trajectory.joint_trajectory.points:
            raise RuntimeError('Unexpected executed trajectory in plan-only result')
        return result


def pose(x, y, z, yaw=0.):
    result = Pose()
    result.position.x, result.position.y, result.position.z = x, y, z
    preview.set_yaw(result, math.degrees(yaw))
    return result


def shape(name, position, kind, dimensions, yaw=0.):
    result = CollisionObject(id=name, operation=CollisionObject.ADD)
    result.header.frame_id = 'world'
    result.pose = pose(*position, yaw=yaw)
    result.primitive_poses = [pose(0., 0., 0.)]
    result.primitives = [SolidPrimitive(type=kind, dimensions=list(dimensions))]
    return result


def cylinder(x, y):
    return shape(CYLINDER, (x, y, TOP + HEIGHT / 2), SolidPrimitive.CYLINDER, (HEIGHT, RADIUS))


def physical_model(output):
    """Convert only the archived cube geometry, inertia, identity and pose."""
    source = SWEEP_ROOT / '2026-11-24_scene_restore' / 'pick_cube_01.sdf'
    document = ET.parse(source)
    model = document.find('model')
    model.set('name', CYLINDER)
    model.find('pose').text = '0 0 0.05 0 0 0'
    link = model.find('link')
    link.set('name', 'cylinder_link')
    mass = float(link.findtext('inertial/mass'))
    inertia = link.find('inertial/inertia')
    transverse = mass * (3*RADIUS**2 + HEIGHT**2) / 12
    axial = mass * RADIUS**2 / 2
    for key, value in [('ixx', transverse), ('iyy', transverse), ('izz', axial)]:
        inertia.find(key).text = f'{value:.16g}'
    for part in ('collision', 'visual'):
        geometry = link.find(f'{part}/geometry')
        geometry.remove(geometry.find('box'))
        cylinder_geometry = ET.SubElement(geometry, 'cylinder')
        ET.SubElement(cylinder_geometry, 'radius').text = str(RADIUS)
        ET.SubElement(cylinder_geometry, 'length').text = str(HEIGHT)
    ET.indent(document)
    document.write(output, encoding='unicode')
    return mass, transverse, axial


def table_spec():
    """Bounds of every swept cylinder in a sector-aligned frame."""
    c, s = math.cos(TABLE_ANGLE), math.sin(TABLE_ANGLE)
    transform = np.array([[c, -s], [s, c]])
    values = np.array([(x, y) for _, _, x, y in points()]) @ transform
    lower, upper = values.min(axis=0) - RADIUS, values.max(axis=0) + RADIUS
    center = transform @ ((lower + upper) / 2)
    return center, upper - lower


def table(scale=1.):
    center, size = table_spec()
    return shape(TABLE, (*center, TOP/2), SolidPrimitive.BOX,
                 (*(size * scale), TOP), TABLE_ANGLE)


def scene_with(live, *objects, omit=()):
    result = deepcopy(live)
    result.world.collision_objects = [obj for obj in result.world.collision_objects
                                      if obj.id not in {held.CUBE_ID, held.SUPPORT_ID, *omit}]
    result.world.collision_objects.extend(objects)
    return result


def saved_states(state, jaw):
    data = deserialize_message((saved.DATA / 'pregrasp_plan.cdr').read_bytes(), MotionPlanResponse)
    trajectory = data.trajectory.joint_trajectory
    if data.error_code.val != 1 or trajectory.joint_names != P.ARM:
        raise RuntimeError('Saved pregrasp plan failed to load')
    rows = [('saved start', np.array(reset.INITIAL))]
    def sample(q):
        rows.append(('saved transit', q))
    P.replay(trajectory, sample, .5, 1.)
    return [(stage, P.state_at(state, q, jaw(1.))) for stage, q in rows]


BOX_CORNERS = np.array(tuple(product((-1., 1.), repeat=3)))
BOX_EDGES = [(i, j) for i, first in enumerate(BOX_CORNERS)
             for j, second in enumerate(BOX_CORNERS)
             if j > i and np.count_nonzero(first != second) == 1]


def convex_hull(points):
    """Convex floor projection of a pad clipped to the cylinder's height."""
    points = sorted(set(map(tuple, points)))
    def half(order):
        chain = []
        for p in order:
            while len(chain) >= 2:
                a, b = chain[-2:]
                if (b[0]-a[0])*(p[1]-b[1]) > (b[1]-a[1])*(p[0]-b[0]):
                    break
                chain.pop()
            chain.append(p)
        return chain[:-1]
    return np.array(half(points) + half(reversed(points)))


def point_distance(polygon, point):
    relative = point - polygon
    edge = np.roll(polygon, -1, axis=0) - polygon
    if np.all(edge[:, 0]*relative[:, 1] >= edge[:, 1]*relative[:, 0]):
        return 0.
    projection = np.clip(np.sum(relative * edge, axis=1) / np.sum(edge * edge, axis=1), 0., 1.)
    return float(np.min(np.linalg.norm(relative - projection[:, None]*edge, axis=1)))


def disk_interval(polygon, axis, radius):
    """Intersection of the jaw line with the pad polygon dilated by a disk."""
    along = polygon @ axis
    across = polygon @ np.array((-axis[1], axis[0]))
    within = abs(across) <= radius
    extent = np.sqrt(radius**2 - across[within]**2)
    crossings = [*(along[within] - extent), *(along[within] + extent)]
    a0, a1 = along, np.roll(along, -1)
    b0, b1 = across, np.roll(across, -1)
    da, db = a1 - a0, b1 - b0
    length = np.hypot(da, db)
    for sign in (-1, 1):
        offset_a = -sign * radius * db / length
        offset_b = sign * radius * da / length
        fraction = np.divide(-(b0 + offset_b), db, out=np.full_like(db, np.inf), where=db != 0)
        crosses = (0 <= fraction) & (fraction <= 1)
        crossings.extend(a0[crosses] + offset_a[crosses] + fraction[crosses]*da[crosses])
    if not crossings:
        raise ValueError('The modeled jaw line does not meet a finite pad contact region')
    return min(crossings), max(crossings)


class Geometry:
    """Reuse the active kinematics and measure cylinder support against each pad face."""

    def __init__(self, kin, base, seed, jaw):
        self.kin, self.base, self.seed, self.jaw = kin, base, seed, jaw
        self.current = np.array([P.joint_values(base)[name] for name in P.ARM])
        self.pads = []
        for name in ('finger_1', 'finger_2'):
            elem = kin.model.find(f"link[@name='{name}']/collision")
            self.pads.append((name, P.origin(elem.find('origin')),
                              P.vector(elem.find('geometry/box').get('size')) / 2))

    def pad_polygons(self, arm, gripper, height):
        values = dict(zip(P.ARM, arm, strict=True)) | gripper
        frames = self.kin.transforms(values)
        for name, local, half in self.pads:
            tf = frames[name] @ local
            vertices = (BOX_CORNERS * half) @ tf[:3, :3].T + tf[:3, 3]
            lower, upper = height - HEIGHT/2, height + HEIGHT/2
            points = [pt[:2] for pt in vertices if lower <= pt[2] <= upper]
            for i, j in BOX_EDGES:
                first, second = vertices[i], vertices[j]
                for z in (lower, upper):
                    if min(first[2], second[2]) < z < max(first[2], second[2]):
                        pt = first + (z - first[2]) / (second[2] - first[2]) * (second - first)
                        points.append(pt[:2])
            if len(points) < 3:
                raise ValueError('Cylinder height does not intersect the pad')
            yield convex_hull(points)

    def gaps(self, arm, gripper, center):
        return tuple(point_distance(polygon, center[:2]) - RADIUS
                     for polygon in self.pad_polygons(arm, gripper, center[2]))

    def midpoint(self, arm, axis, penetration):
        """Fit the disk between both finite pad polygons at cylinder height."""
        origin = self.kin.fk(arm)[0]
        def limits(opening):
            edges = []
            for polygon in self.pad_polygons(arm, self.jaw(opening), origin[2]):
                relative = polygon - origin[:2]
                along = relative @ axis[:2]
                interval = disk_interval(relative, axis[:2], RADIUS - penetration)
                edges.append((float(along.mean()), interval))
            edges.sort(key=lambda item: item[0])
            return edges[0][1][1], edges[1][1][0]

        # Fully open pads can leave the jaw centerline projection entirely.
        # At 50% aperture both finite pads still bracket the contact region.
        lo, hi = 0., .5
        if limits(lo)[1] >= limits(lo)[0] or limits(hi)[1] <= limits(hi)[0]:
            raise ValueError('Cylinder diameter is not bracketed by the jaw aperture')
        for _ in range(19):
            opening = (lo + hi) / 2
            lower, upper = limits(opening)
            if upper < lower:
                lo = opening
            else:
                hi = opening
        opening = (lo + hi) / 2
        lower, upper = limits(opening)
        return opening, (lower + upper) / 2

    def candidates(self, center, yaw, upper, *, near_first=False):
        offsets = range(-8, 9)
        if near_first:
            offsets = (0, *(sign*i for i in range(1, 9) for sign in (1, -1)))
        for offset in offsets:
            angle = yaw + math.radians(2.5 * offset)
            axis = np.array((math.cos(angle), math.sin(angle), 0.))
            found = []
            for seed in (self.seed, self.current, np.zeros_like(self.current)):
                original = self.kin.high[1]
                self.kin.high[1] = upper
                try:
                    q = self.kin.solve(center, None, seed, 75, closing_axis=axis)
                finally:
                    self.kin.high[1] = original
                actual, _, _, _, closing, _ = self.kin.fk(q, True)
                if any(np.max(abs(q - old)) < .001 for old in found):
                    continue
                found.append(q)
                error = float(np.linalg.norm(actual - center))
                alignment = closing @ axis >= math.cos(math.radians(1.))
                yield error, alignment, angle, axis, q

    def balance(self, center, candidate, cap):
        _, _, angle, axis, q = candidate
        original = self.kin.high[1]
        self.kin.high[1] = cap
        try:
            for _ in range(5):
                _, shift = self.midpoint(q, axis, 0.)
                target = center - shift * axis
                next_q = self.kin.solve(target, None, q, 75, closing_axis=axis)
                if np.max(abs(next_q - q)) < 1e-7:
                    q = next_q
                    break
                q = next_q
            actual, _, _, _, closing, _ = self.kin.fk(q, True)
            opening, shift = self.midpoint(q, axis, 0.)
            residual = float(np.linalg.norm(actual + shift * axis - center))
            if residual > .00015 or closing @ axis < math.cos(math.radians(1.)):
                raise ValueError('The balanced pad midpoint misses the IK criteria')
            first = self.gaps(q, self.jaw(opening), center)
            close, _ = self.midpoint(q, axis, .0001)
            stop = self.gaps(q, self.jaw(close), center)
            if max(map(abs, first)) > .00012 or min(stop) < -.00025 or max(stop) > -.00002:
                raise ValueError('Balanced jaw gaps exceed the existing contact bounds')
            near_pad = next(self.pad_polygons(q, self.jaw(opening), center[2])).mean(axis=0)
            toward_finger_1 = float(np.dot(shift*axis[:2], near_pad - actual[:2])) > 0
            return dict(arm=q, axis=axis, angle=angle, tool_xyz=actual, first_opening=opening,
                        close=close, first_gaps=first, stopped_gaps=stop,
                        midpoint_shift=shift, toward_finger_1=toward_finger_1, residual=residual)
        finally:
            self.kin.high[1] = original


class Rejected(RuntimeError):
    """A geometric or trajectory failure at one sweep point."""


class InfrastructureError(RuntimeError):
    """A stop condition for the batch."""


def bottom_gap(tf):
    z_axis = tf[2, 2]
    extent = HEIGHT/2 * abs(z_axis) + RADIUS * math.sqrt(max(0., 1 - z_axis*z_axis))
    return float(tf[2, 3] - extent - TOP)


class Check:
    def __init__(self, local, *, distance=True):
        self.local = local
        from moveit.core.collision_detection import CollisionRequest
        self.request = CollisionRequest()
        self.request.distance = distance
        self.minimum = math.inf

    def __call__(self, state):
        from moveit.core.collision_detection import CollisionResult
        self.local.set_current_state(state)
        result = CollisionResult()
        self.local.check_collision(self.request, result)
        if result.collision:
            raise Rejected('private collision check failed')
        if self.request.distance and 0 <= result.distance < 10.:
            self.minimum = min(self.minimum, result.distance)

    def millimetres(self):
        return self.minimum * 1000 if math.isfinite(self.minimum) else None


def task_pick(node, scene, model, geometry, target, grasp, *, preclose_scenes=None, distance=True):
    kin, base, jaw = geometry.kin, scene.robot_state, geometry.jaw
    upper = kin.high.copy()
    upper[1] = min(upper[1], math.radians(42.))
    pickup_cap = upper[1] - math.radians(.04)
    close = jaw(grasp['close'])
    preclose = jaw(1. - .025 / 1.14)
    opened = P.local_scene(scene, model)
    opening_check = Check(opened, distance=distance)

    def arm_state(q, aperture):
        return P.state_at(base, q, aperture)

    def arm_limits(q, limit):
        if np.any(q < kin.low-1e-7) or np.any(q > limit+1e-7):
            raise Rejected('joint limit exceeded')

    def open_check(q, descent=False):
        arm_limits(q, upper if descent else kin.high)
        opening_check(arm_state(q, preclose))

    q0 = geometry.current
    start_check = Check(opened, distance=distance)
    stage = 'pre-close'
    try:
        # Each candidate in this private scene shares the same start and pre-close.
        # The caller's cache is confined to one synchronous candidate search.
        if preclose_scenes is None or not any(saved is scene for saved in preclose_scenes):
            open_ = jaw(1.)
            for t in np.linspace(0, 1, 101):
                start_check(arm_state(q0, {name: open_[name] + t*(preclose[name] - open_[name])
                                           for name in P.GRIPPER}))
            if preclose_scenes is not None:
                preclose_scenes.append(scene)
        stage = '40 mm descent'
        old = kin.high[1]
        try:
            kin.high[1] = pickup_cap
            descent, _ = P.plan_descent(kin, grasp['tool_xyz'], grasp['axis'], grasp['arm'], 0., open_check)
        finally:
            kin.high[1] = old

        stage = 'closure'
        memory_check()
        closed = P.local_scene(scene, model)
        for finger in ('finger_1', 'finger_2'):
            closed.allowed_collision_matrix.set_entry(finger, target.id, True)
        closure_check = Check(closed, distance=distance)
        closure = P.timed_path([[preclose[n] for n in P.GRIPPER], [close[n] for n in P.GRIPPER]],
                               P.GRIPPER, 4.)
        center = np.array((target.pose.position.x, target.pose.position.y, target.pose.position.z))
        def check_close(q):
            grip = dict(zip(P.GRIPPER, q, strict=True))
            closure_check(arm_state(grasp['arm'], grip))
            gaps = geometry.gaps(grasp['arm'], grip, center)
            if min(gaps) < -.001 or (min(gaps) <= 0 and max(gaps) > .0002):
                raise Rejected('pad contact penetration or balance exceeds existing bounds')
        P.replay(closure, check_close, .5, 1.)

        state = arm_state(grasp['arm'], close)
        closed.set_current_state(state)
        tool = closed.current_state.get_pose(held.TOOL_LINK)
        attached, relation = P.attach_to_grasp(target, tool)
        local_held = P.local_scene(scene_with(scene, omit=(target.id,)), model)
        lift_check = Check(local_held, distance=distance)
        minimum = {}
        lifts = []
        q = grasp['arm']
        for stage, rise, step, duration in (('initial 5 mm lift', .005, .00025, 8.),
                                             ('extra 20 mm lift', .020, .0005, 18.)):
            memory_check()
            start, direction, _, _ = kin.fk(q)
            knots = [q]
            for height in np.linspace(0., rise, round(rise / step) + 1)[1:]:
                xyz = start + np.array((0., 0., height))
                nxt = kin.solve(xyz, direction, knots[-1], 100)
                actual, approach, _, _ = kin.fk(nxt)
                if (np.linalg.norm(actual-xyz) > .00015 or
                        approach @ direction < math.cos(math.radians(2.)) or
                        max(abs(nxt - knots[-1])) > .04):
                    raise Rejected(f'IK misses the vertical path at {height*1000:.2f} mm')
                knots.append(nxt)
            lift = P.timed_path(knots, P.ARM, duration)
            gap_min = math.inf
            last_height = start[2]
            initial = stage.startswith('initial')
            def check_lift(sample):
                nonlocal gap_min, last_height
                arm_limits(sample, upper)
                test = arm_state(sample, close)
                test.attached_collision_objects = [attached]
                local_held.set_current_state(test)
                tool_world = P.pose_transform(local_held.current_state.get_pose(held.TOOL_LINK))
                gap = bottom_gap(tool_world @ relation)
                gap_min = min(gap_min, gap)
                local_held.allowed_collision_matrix.set_entry(target.id, TABLE, initial and gap < .00015)
                if (gap < (-.00015 if initial else .0025) or
                        np.linalg.norm(tool_world[:2, 3] - start[:2]) > .0002 or
                        tool_world[2, 3] < last_height - .000005):
                    raise Rejected('held cylinder violates vertical clearance or alignment')
                last_height = max(last_height, tool_world[2, 3])
                lift_check(test)
            P.replay(lift, check_lift, .07, .25)
            minimum[stage] = 1000 * gap_min
            q = knots[-1]
            lifts.append(lift)

        stage = 'MoveIt transit'
        memory_check()
        transit, _ = P.plan_transit(node, scene, target, np.array(descent.points[0].positions), open_check)
        return dict(transit=transit, descent=descent, closure=closure, lifts=lifts, attached=attached,
                    minimum_transit_descent_clearance_mm=opening_check.millimetres(),
                    minimum_nonallowed_closure_clearance_mm=closure_check.millimetres(),
                    minimum_nonallowed_lift_clearance_mm=lift_check.millimetres(),
                    minimum_initial_table_gap_mm=minimum['initial 5 mm lift'],
                    minimum_extra_table_gap_mm=minimum['extra 20 mm lift'])
    except (Rejected, RuntimeError, ValueError) as error:
        if isinstance(error, InfrastructureError) or str(error).startswith(('Available memory', 'Runner RSS', 'Memory monitoring', 'Action ', 'Unexpected executed')):
            raise
        raise Rejected(f'{stage}: {error}') from error


def record_grasp(row, grasp):
    row.update(
        best_jaw_yaw_deg=math.degrees(grasp['angle']),
        joint_2_deg=math.degrees(grasp['arm'][1]),
        ik_residual_mm=1000*grasp['residual'],
        first_gap_finger_1_mm=1000*grasp['first_gaps'][0],
        first_gap_finger_2_mm=1000*grasp['first_gaps'][1],
        closure_gap_finger_1_mm=1000*grasp['stopped_gaps'][0],
        closure_gap_finger_2_mm=1000*grasp['stopped_gaps'][1],
        first_contact_opening=grasp['first_opening'],
        closure_opening=grasp['close'],
        midpoint_toward_finger_1_mm=1000*abs(grasp['midpoint_shift'])*(1 if grasp['toward_finger_1'] else -1))


def pickup_point(node, live, model, geometry, radius, azimuth, x, y):
    memory_check()
    target = cylinder(x, y)
    center = np.array((x, y, TOP + HEIGHT / 2))
    natural = math.radians(azimuth - 65.)
    cap = min(geometry.kin.high[1], math.radians(42.)) - math.radians(.04)
    nominal = list(geometry.candidates(center, natural, cap))
    acceptable = [g for g in nominal if g[0] <= .00015 and g[1]]
    best = min(nominal, key=lambda g: (not g[1], g[0]))
    row = dict(radius_mm=radius, azimuth_deg=azimuth, x_m=x, y_m=y, ik_result=bool(acceptable),
               best_jaw_yaw_deg=math.degrees(best[2]), joint_2_deg=math.degrees(best[4][1]),
               ik_residual_mm=1000*best[0], cap_only=False, full_preview=False)
    if not acceptable:
        uncapped = list(geometry.candidates(center, natural, geometry.kin.high[1]))
        cap_only = any(g[0] <= .00015 and g[1] for g in uncapped)
        row.update(cap_only=cap_only, failure_stage='IK cap' if cap_only else 'reach',
                   reason='No yaw candidate meets 0.15 mm position and 1 deg jaw-axis IK criteria')
        feasible = [g for g in uncapped if g[0] <= .00015 and g[1]]
        if feasible:
            alternative = min(feasible, key=lambda g: g[0])
            row.update(uncapped_joint_2_deg=math.degrees(alternative[4][1]),
                       uncapped_residual_mm=1000*alternative[0])
        return row
    balanced = []
    issues = []
    for candidate in acceptable:
        try:
            balanced.append(geometry.balance(center, candidate, cap))
        except ValueError as error:
            issues.append(str(error))
    if not balanced:
        row.update(failure_stage='contact balance', reason=' | '.join(dict.fromkeys(issues)))
        return row
    scene = scene_with(live, table(), target)
    scene.robot_state = geometry.base
    node.private_world = [CollisionObject(id=name, operation=CollisionObject.REMOVE)
                          for name in (held.CUBE_ID, held.SUPPORT_ID)] + [table(), target]
    open_scene = P.local_scene(scene, model)
    for grasp in balanced:
        clearance = Check(open_scene)
        try:
            state = P.state_at(geometry.base, grasp['arm'], geometry.jaw(1. - .025 / 1.14))
            clearance(state)
        except Rejected:
            grasp['clearance'] = -math.inf
        else:
            grasp['clearance'] = clearance.minimum
    balanced.sort(key=lambda g: (g['residual'], -g['clearance']))
    record_grasp(row, balanced[0])
    issues = []
    for grasp in balanced:
        try:
            result = task_pick(node, scene, model, geometry, target, grasp)
        except Rejected as error:
            issues.append(str(error))
        else:
            record_grasp(row, grasp)
            row.update(full_preview=True, **{k: v for k, v in result.items() if k.startswith('minimum_')})
            return row
    row.update(failure_stage=issues[0].partition(':')[0], reason=' | '.join(dict.fromkeys(issues)))
    return row
