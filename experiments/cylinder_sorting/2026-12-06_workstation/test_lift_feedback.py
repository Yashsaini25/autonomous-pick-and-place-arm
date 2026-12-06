"""Regression checks for the workstation's lift-measurement selection."""

import math
from threading import Event
import time
import unittest

import station  # Configures the existing simulation and planner import paths.
from lift_feedback import LiftFeedback, Observation, first_correlated, pose_from_component


class LiftCorrelationTest(unittest.TestCase):
    def test_rejects_old_messages_and_wrong_entity(self):
        pose = pose_from_component(b'0.038 0.135 0.05 0 0 0')
        state = Observation('state', 12., 22., 41, pose)
        candidates = [
            Observation('dynamic', 11.99, 22.1, 41, pose),
            Observation('dynamic', 12.01, 21.9, 41, pose),
            Observation('dynamic', 12.01, 22.1, 42, pose),
            Observation('dynamic', 12.101, 22.1, 41, pose),
        ]
        self.assertIsNone(first_correlated(candidates, state, 22.))

    def test_never_skips_a_timely_low_reading_to_find_a_higher_pose(self):
        seated = pose_from_component(b'0.038 0.135 0.05 0 0 0')
        raised = pose_from_component(b'0.038 0.135 0.055 0 0 0')
        state = Observation('state', 12., 22., 41, seated)
        first = Observation('dynamic', 12.015, 22.1, 41, seated)
        later = Observation('dynamic', 12.035, 22.15, 41, raised)
        self.assertIs(first_correlated([first, later], state, 22.), first)

    def test_pose_component_rpy_conversion(self):
        pose = pose_from_component(b'0.038 0.135 0.055 0 0 1.5707963267948966')
        self.assertAlmostEqual(pose.position.z, .055)
        self.assertAlmostEqual(pose.orientation.z, math.sqrt(.5))
        self.assertAlmostEqual(pose.orientation.w, math.sqrt(.5))

    def test_result_dispatches_state_before_endpoint_correlation(self):
        monitor = LiftFeedback.__new__(LiftFeedback)
        monitor.stop_probe = Event()
        monitor.probe = None
        monitor.epochs = []
        requested = Event()
        pose = pose_from_component(b'0.038 0.135 0.055 0 0 0')
        state = Observation('state', 12., 22., 41, pose)

        def capture(row, deadline):
            requested.set()
            return state

        monitor.capture_state = capture
        monitor.controller_result(time.monotonic(), 11.98, 11.99, {'arm_sim_stamp': 11.995})
        self.assertTrue(requested.wait(.5))
        monitor.post_probe.join()
        self.assertIs(monitor.post_state, state)


if __name__ == '__main__':
    unittest.main()
