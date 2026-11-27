"""Read-only measured-grasp geometry and pickup-site checks.

Use x and y in metres in the world frame and cube_yaw in degrees.
The helpers use the saved start and original 41.96 degree pickup IK
cap. They do not contact Gazebo, plan transit, or issue motion.
"""

from dataclasses import dataclass
from functools import lru_cache
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from xml.etree import ElementTree as ET

# The existing experiment module contains the original pad metrics.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import preview
import restore_scene
from moveit_msgs.msg import CollisionObject, PlanningScene, RobotState
from robot_arm_control.planning_ground import ground_object
from shape_msgs.msg import SolidPrimitive


PAD_ANGLE_LIMIT_DEG = 1.6
P = preview.p


@dataclass
class Candidate:
    """One balanced IK solution with the original generator input."""

    original: tuple
    metrics: dict
    generator_order: int
    arm: object
    closed_state: object

    @property
    def pad_angle(self):
        return max(self.metrics['pad_angle_f1'], self.metrics['pad_angle_f2'])

    @property
    def edge_distance(self):
        return min(self.metrics['edge_dist_f1_mm'], self.metrics['edge_dist_f2_mm'])

    @property
    def rank(self):
        return self.edge_distance, -self.pad_angle, -self.generator_order


@lru_cache(maxsize=1)
def _inputs():
    urdf = P.held.SRC / 'six_dof_robot_description/urdf/robot_fourbar_moveit.urdf'
    seed, jaw = P.load_pick_inputs()
    start = dict(zip(P.ARM, preview.INITIAL, strict=True)) | jaw(1.)
    state = RobotState()
    state.joint_state.name = list(start)
    state.joint_state.position = list(start.values())
    kin = P.held.Kinematics(ET.parse(urdf).getroot(), state)
    kin.high[1] = min(kin.high[1], math.radians(42.)) - math.radians(.04)
    return kin, state, seed, jaw


def _cube_pose(x, y, cube_yaw):
    if not all(map(math.isfinite, (x, y, cube_yaw))):
        raise ValueError('x, y and cube_yaw must be finite')
    pose = P.held.Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, .05
    preview.set_yaw(pose, cube_yaw)
    return pose


def cube_transform(x, y, cube_yaw):
    """Build the slab-height cube transform used by the saved approach."""
    return P.pose_transform(_cube_pose(x, y, cube_yaw))


def inspect_candidates(kin, base, seed, jaw, tf):
    """Return aligned IK availability and balanced candidates in planner order."""
    generated = list(_generate(kin, base, seed, tf))
    # Retained for the archived grid runner and its aligned-IK diagnostic.
    aligned = any(face.endswith('X') and heading == 0.
                  for face, heading, _, _ in generated)
    return aligned, list(_balanced(kin, base, jaw, tf, generated))


def _generate(kin, base, seed, tf):
    current = preview.np.array([P.joint_values(base)[name] for name in P.ARM])
    return preview.saved_candidates(kin, tf[:3, 3], tf, seed, current)


def _balanced(kin, base, jaw, tf, generated):
    for order, candidate in enumerate(generated):
        face, heading, axis, nominal = candidate
        try:
            arm, opening, closed, _, _ = P.choose_balanced_grasp(kin, base, nominal, axis, tf, jaw)
        except RuntimeError as error:
            if str(error) != 'No closing target brought both fingers into contact together':
                raise
            continue
        proxy_plan = dict(grasp_face=face, grasp_yaw_adjustment_deg=heading,
                          gripper_contact_opening=opening, stages={'descent':
                          SimpleNamespace(points=[SimpleNamespace(positions=arm)])})
        yield Candidate(candidate, preview.metrics(kin, base, proxy_plan, tf, jaw), order, arm, closed)


@dataclass(frozen=True)
class GraspResult:
    passed: bool
    reason: str
    relative_yaw_deg: float | None = None
    pad_angle_deg: float | None = None
    edge_distance_mm: float | None = None
    jaw_yaw_deg: float | None = None

    def __bool__(self):
        return self.passed


@dataclass(frozen=True)
class SupportResult:
    passed: bool
    reason: str
    footprint_margin_mm: float

    def __bool__(self):
        return self.passed


def _target_pose(name):
    xyz, yaw = restore_scene.TARGETS[name]
    pose = P.held.Pose()
    pose.position.x, pose.position.y, pose.position.z = xyz
    preview.set_yaw(pose, yaw)
    return pose


def pick_site(x, y, cube_yaw):
    """Check cube seating and projected footprint on the saved pickup support."""
    np = preview.np
    cube = cube_transform(x, y, cube_yaw)
    support = _target_pose(P.held.SUPPORT_ID)
    center = P.pose_transform(support)[:2, 3]
    footprint = abs(cube[:2, 3] - center) + abs(cube[:2, :3]) @ (np.array(P.held.CUBE_SIZE) / 2)
    margin = float(min(np.array(P.held.SUPPORT_SIZE[:2]) / 2 - footprint))
    if abs(P.held.cube_clearance(cube, support)) > .00015:
        return SupportResult(False, 'cube is not seated at support height', 1000 * margin)
    if margin < 0:
        return SupportResult(False, 'cube overhangs the pickup support', 1000 * margin)
    return SupportResult(True, 'cube footprint fits the pickup support', 1000 * margin)


@lru_cache(maxsize=1)
def _scene_inputs():
    src = P.held.SRC
    model = P.held.RobotModel(
        str(src / 'six_dof_robot_description/urdf/robot_fourbar_moveit.urdf'),
        str(src / 'six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'))
    return model, restore_scene.load_definitions()


def _grasp_scenes(pose):
    model, definitions = _scene_inputs()
    snapshot = PlanningScene()
    objects = [ground_object()]
    for name, (_, size) in definitions.items():
        obj = CollisionObject(id=name, operation=CollisionObject.ADD)
        obj.header.frame_id = 'world'
        obj.pose = pose if name == P.held.CUBE_ID else _target_pose(name)
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
        local = P.held.Pose()
        local.orientation.w = 1.
        obj.primitive_poses = [local]
        objects.append(obj)
    snapshot.world.collision_objects = objects
    opened, closing = (P.local_scene(snapshot, model) for _ in range(2))
    for finger in ('finger_1', 'finger_2'):
        closing.allowed_collision_matrix.set_entry(finger, P.held.CUBE_ID, True)
    return opened, closing


def _grasp_collision(opened, closing, base, jaw, candidate):
    for opening, label in ((1., 'open'), (1. - .025 / 1.14, 'preclosed')):
        if not P.clear(opened, P.state_at(base, candidate.arm, jaw(opening))):
            return f'{label} grasp state collides'
    if not P.clear(closing, candidate.closed_state):
        return 'contact grasp state collides'
    return None


@lru_cache(maxsize=512)
def _evaluate(x, y, cube_yaw, forced_relative_yaw=None):
    kin, base, seed, jaw = _inputs()
    pose = _cube_pose(x, y, cube_yaw)
    tf = P.pose_transform(pose)
    if forced_relative_yaw is None:
        generated = list(_generate(kin, base, seed, tf))
    else:
        # A forced trial uses +X with its archived offset. Generate it as
        # zero adjustment in a rotated frame to reuse the same IK checks.
        rotated = cube_transform(x, y, cube_yaw - forced_relative_yaw)
        generated = [('+X', -forced_relative_yaw, axis, arm)
                     for face, heading, axis, arm in _generate(kin, base, seed, rotated)
                     if face == '+X' and heading == 0.]
    if not generated:
        return GraspResult(False, 'no candidate passed IK')
    candidates = sorted(_balanced(kin, base, jaw, tf, generated), key=lambda c: c.rank, reverse=True)
    if not candidates:
        return GraspResult(False, 'no candidate reached balanced pad contact')

    opened, closing = _grasp_scenes(pose)
    rejected = []
    for candidate in candidates:
        yaw = candidate.metrics['jaw_axis_yaw']
        collision = _grasp_collision(opened, closing, base, jaw, candidate)
        if candidate.pad_angle > PAD_ANGLE_LIMIT_DEG:
            reason = f'pad angle {candidate.pad_angle:.6g} deg exceeds {PAD_ANGLE_LIMIT_DEG:g} deg'
            if collision:
                reason = f'{reason} and {collision}'
        else:
            reason = collision
        result = GraspResult(reason is None, reason or 'grasp states clear and pad angle within limit',
                             math.remainder(cube_yaw - yaw, 180.), candidate.pad_angle,
                             candidate.edge_distance, yaw)
        if result:
            return result
        rejected.append(result)
    return rejected[0]


def jaw_yaw_for(x, y, cube_yaw):
    """Return the selected usable jaw yaw in degrees, or None if absent."""
    result = graspable(x, y, cube_yaw)
    return result.jaw_yaw_deg if result else None


def graspable(x, y, cube_yaw):
    """Select any collision-free planner candidate within the pad-angle limit."""
    return _evaluate(x, y, cube_yaw)
