"""Regression cases for stale controller stamps and planning shutdown."""

import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("2026-12-06_workstation")))
import station
from carry_feedback import Arm, CarryFeedbackError, PhysicsAlignment, PhysicsSample
from rclpy.executors import ExternalShutdownException

cycle = sys.modules[station.w.PlanNode.__module__]


class ControllerClockAdmissionTest(unittest.TestCase):
    def test_repeated_arm_stamp_with_fresh_receipts_is_rejected(self):
        arm = Arm(37.743, 10.332, (0.,)*5)
        pose = PhysicsSample(31, 38.075, 10.332, 10.332, (.3, 0., 0.),
                             1000, (0.,)*5, (0.,)*6)
        with self.assertRaisesRegex(CarryFeedbackError, "more than 100 ms from the simulation clock"):
            PhysicsAlignment().check([arm], [pose], 10.333, lambda *_: pose.xyz,
                                     clock=(38.076, 10.333))

    def test_clock_and_pose_stall_reject_recent_arm_receipt(self):
        arm = Arm(37.743, 11.110, (0.,)*5)
        pose = PhysicsSample(31, 37.743, 11., 11., (.3, 0., 0.),
                             1000, (0.,)*5, (0.,)*6)
        with self.assertRaisesRegex(CarryFeedbackError, "cylinder feedback exceeds"):
            PhysicsAlignment().check([arm], [pose], 11.111, lambda *_: pose.xyz,
                                     clock=(37.743, 11.))

    def test_context_shutdown_during_plan_is_not_success(self):
        node = SimpleNamespace(private_world=[], timing=Mock())
        goal = cycle.c.MoveGroup.Goal()
        goal.planning_options.plan_only = True
        client = Mock()
        sent = client.send_goal_async.return_value
        sent.done.return_value = True
        handle = sent.result.return_value
        handle.accepted = True
        handle.get_result_async.return_value.done.return_value = False
        handle.cancel_goal_async.return_value.done.return_value = False
        with (patch.object(cycle, "ActionClient", return_value=client),
              patch.object(cycle.rclpy, "spin_until_future_complete"),
              patch.object(cycle.rclpy, "spin_once", side_effect=ExternalShutdownException)):
            with self.assertRaisesRegex(RuntimeError, "Planning cancellation not acknowledged"):
                station.w.PlanNode.action(node, cycle.c.MoveGroup, "/move_action", goal)
        handle.cancel_goal_async.assert_called_once()
        client.destroy.assert_called_once()


if __name__ == "__main__":
    unittest.main()
