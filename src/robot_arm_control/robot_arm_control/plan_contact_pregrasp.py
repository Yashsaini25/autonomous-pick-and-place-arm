#!/usr/bin/env python3
"""Plan a provisional fingertip pre-grasp; never execute or update the scene.

The contact reference estimates a 20 mm cube's contact station at approximately
0.267565 gripper openness using collision boxes and four-bar geometry. It is
not a physical calibration. This script holds the current gripper configuration
in planning; it does not close the gripper, descend, or validate a complete pick.

Run directly from the workspace after the updated MoveIt model is loaded:
python3 src/robot_arm_control/robot_arm_control/plan_contact_pregrasp.py
"""

import argparse
import math
import xml.etree.ElementTree as ET

from moveit_msgs.srv import GetPlanningScene
from rcl_interfaces.srv import GetParameters
import rclpy

if __package__:
    from .pregrasp_diagnostics import Diagnostics
else:
    from pregrasp_diagnostics import Diagnostics


CONTACT_OFFSET = (-0.009400889555118164, -0.12084581491708515, 0.01325)


def validate_model(description, semantic):
    """Reject stale or differently calibrated running models."""
    model = ET.fromstring(description)
    srdf = ET.fromstring(semantic)
    joint = model.find("joint[@name='grasp_contact_joint']")
    if joint is None:
        raise RuntimeError('MoveIt has not loaded grasp_contact; '
                           'an approved model reload is required')
    parent, child, origin = (joint.find(tag) for tag in
                             ('parent', 'child', 'origin'))
    if (joint.get('type') != 'fixed' or parent is None or child is None or
            origin is None or parent.get('link') != 'link_5' or
            child.get('link') != 'grasp_contact' or
            model.find("link[@name='grasp_contact']") is None):
        raise RuntimeError('Unexpected grasp_contact frame definition')
    xyz = tuple(float(v) for v in origin.get('xyz', '').split())
    rpy = tuple(float(v) for v in origin.get('rpy', '0 0 0').split())
    if (len(xyz) != 3 or len(rpy) != 3 or
            not all(math.isclose(a, b, rel_tol=0.0, abs_tol=1e-9)
                    for a, b in zip(xyz, CONTACT_OFFSET)) or
            not all(math.isclose(v, 0.0, abs_tol=1e-9) for v in rpy)):
        raise RuntimeError('Loaded contact calibration differs from this script')
    chain = srdf.find("group[@name='arm']/chain")
    if chain is None or chain.get('tip_link') != 'grasp_contact':
        raise RuntimeError('Loaded arm IK tip is not grasp_contact; '
                           'an approved model reload is required')


class ContactPlanner(Diagnostics):
    """Reuse the bounded IK, FK, validity and joint-goal planning workflow."""

    def run(self):
        """Check the active calibration and scene before requesting plans."""
        request = GetParameters.Request()
        request.names = [
            'robot_description', 'robot_description_semantic',
            'robot_description_kinematics.arm.position_only_ik',
        ]
        response = self.call(
            GetParameters, '/move_group/get_parameters', request)
        validate_model(response.values[0].string_value,
                       response.values[1].string_value)
        if response.values[2].type != 1 or not response.values[2].bool_value:
            raise RuntimeError('Position-only IK is not enabled in MoveIt')
        request = GetPlanningScene.Request()
        request.components.components = 16
        scene = self.call(GetPlanningScene, '/get_planning_scene', request).scene
        ids = {obj.id for obj in scene.world.collision_objects}
        if not {'ground_plane', 'pick_cube_01'} <= ids:
            raise RuntimeError('Planning scene must contain ground_plane '
                               'and pick_cube_01; nothing changed')
        print('Provisional contact frame verified. Orientation is unconstrained; '
              'a pre-grasp plan does not establish a feasible final grasp.')
        return super().run()


def main():
    """Accept Cartesian pre-grasp targets, with no execution option."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', nargs=3, type=float,
                        default=[0.25, 0.15, 0.08])
    parser.add_argument('--radius', type=float, default=0.02,
                        help='Pre-grasp sphere radius in metres')
    parser.add_argument('--ik-only', action='store_true',
                        help='Verify a candidate without requesting a plan')
    args = parser.parse_args()
    if (not all(math.isfinite(v) for v in args.target + [args.radius]) or
            args.radius <= 0):
        parser.error('Use finite coordinates and a positive radius')
    args.group = 'arm'
    args.frame = 'world'
    args.link = 'grasp_contact'
    args.offset = [0.0, 0.0, 0.0]
    args.iterations = 1
    rclpy.init()
    node = ContactPlanner(args)
    try:
        return node.run()
    except (RuntimeError, TimeoutError, ValueError, ET.ParseError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
