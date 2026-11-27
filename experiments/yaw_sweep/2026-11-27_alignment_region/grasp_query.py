"""Read-only measured-grasp geometry for the saved pickup setup.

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


PAD_ANGLE_LIMIT_DEG = 1.6
P = preview.p


@dataclass
class Candidate:
    """One balanced IK solution with the original generator input."""

    original: tuple
    metrics: dict
    generator_order: int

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
    state = SimpleNamespace(joint_state=SimpleNamespace(name=list(start),
                            position=list(start.values())))
    kin = P.held.Kinematics(ET.parse(urdf).getroot(), state)
    kin.high[1] = min(kin.high[1], math.radians(41.96))
    return kin, state, seed, jaw


def cube_transform(x, y, cube_yaw):
    """Build the slab-height cube transform used by the saved approach."""
    if not all(map(math.isfinite, (x, y, cube_yaw))):
        raise ValueError('x, y and cube_yaw must be finite')
    pose = P.held.Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, .05
    preview.set_yaw(pose, cube_yaw)
    return P.pose_transform(pose)


def inspect_candidates(kin, base, seed, jaw, tf):
    """Return aligned IK availability and balanced candidates in planner order."""
    current = preview.np.array([P.joint_values(base)[name] for name in P.ARM])
    generated = list(preview.saved_candidates(kin, tf[:3, 3], tf, seed, current))
    # Zero adjustment on a Y face is a 90 degree relative grasp.
    aligned = any(face.endswith('X') and heading == 0.
                  for face, heading, _, _ in generated)
    alternatives = []
    for order, candidate in enumerate(generated):
        face, heading, axis, nominal = candidate
        try:
            arm, opening, _, _, _ = P.choose_balanced_grasp(kin, base, nominal, axis, tf, jaw)
        except RuntimeError as error:
            if str(error) != 'No closing target brought both fingers into contact together':
                raise
            continue
        proxy_plan = dict(grasp_face=face, grasp_yaw_adjustment_deg=heading,
                          gripper_contact_opening=opening, stages={'descent':
                          SimpleNamespace(points=[SimpleNamespace(positions=arm)])})
        alternatives.append(Candidate(candidate, preview.metrics(kin, base, proxy_plan, tf, jaw), order))
    return aligned, alternatives


@lru_cache(maxsize=512)
def _evaluate(x, y, cube_yaw):
    kin, base, seed, jaw = _inputs()
    aligned, candidates = inspect_candidates(kin, base, seed, jaw, cube_transform(x, y, cube_yaw))
    return aligned, max(candidates, key=lambda candidate: candidate.rank, default=None)


def jaw_yaw_for(x, y, cube_yaw):
    """Return the best modeled jaw yaw in degrees, or None if absent."""
    _, candidate = _evaluate(x, y, cube_yaw)
    return candidate.metrics['jaw_axis_yaw'] if candidate is not None else None


def graspable(x, y, cube_yaw):
    """Return (passed, reason) for the aligned-IK and pad-angle screening rule."""
    return _screen(*_evaluate(x, y, cube_yaw))


def _screen(aligned, candidate):
    if not aligned:
        return False, 'aligned IK failed'
    if candidate is None:
        return False, 'no balanced contact candidate'
    if candidate.pad_angle > PAD_ANGLE_LIMIT_DEG:
        return False, (f'maximum pad angle {candidate.pad_angle:.6g} deg exceeds '
                       f'{PAD_ANGLE_LIMIT_DEG:g} deg')
    return True, 'aligned IK and pad-angle screen passed'
