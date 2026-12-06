"""Verify fail-closed clock and age semantics without changing guard policy."""

from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import station
from carry_feedback import Arm, CarryFeedbackError, PhysicsAlignment, PhysicsSample, SimulationClock
from effort_monitor import EffortPolicy


class ClockSemanticsTest(unittest.TestCase):
    def setUp(self):
        self.arm = Arm(10.,20.,(0.,)*5)
        self.pose = PhysicsSample(7,10.,20.,20.001,(.3,0.,0.),1000,(0.,)*5,(0.,)*6)

    def check(self, arm, pose, clock, now):
        PhysicsAlignment().check([arm],[pose],now,lambda *_:(.3,0.,0.),clock=clock)

    def test_duplicate_clock_cannot_keep_a_paused_simulator_fresh(self):
        observer = SimulationClock.__new__(SimulationClock)
        observer.latest = observer.error = None
        msg = SimpleNamespace(clock=SimpleNamespace(sec=10,nanosec=0))
        with patch('carry_feedback.time.monotonic',side_effect=[20.,20.2]):
            observer.receive(msg)
            observer.receive(msg)
        self.assertEqual(observer.sample(),(10.,20.))
        fresh_delivery = replace(self.pose,producer_s=20.201,wall_s=20.202)
        with self.assertRaisesRegex(CarryFeedbackError,'simulation clock exceeds'):
            self.check(replace(self.arm,wall_s=20.202),fresh_delivery,observer.sample(),20.203)

    def test_regressing_clock_latches_an_error(self):
        observer = SimulationClock.__new__(SimulationClock)
        observer.latest = (10.,20.)
        observer.error = None
        observer.receive(SimpleNamespace(clock=SimpleNamespace(sec=9,nanosec=999_000_000)))
        with self.assertRaisesRegex(CarryFeedbackError,'clock regressed'):
            observer.sample()

    def test_physics_can_advance_while_controller_receipt_goes_stale(self):
        fresh_pose = replace(self.pose,sim_s=10.15,producer_s=20.20,wall_s=20.201)
        with self.assertRaisesRegex(CarryFeedbackError,'arm feedback exceeds'):
            self.check(self.arm,fresh_pose,(10.15,20.201),20.202)

    def test_controller_can_advance_while_cylinder_delivery_is_late(self):
        # A new receiver timestamp cannot conceal the old producer timestamp.
        late_pose = replace(self.pose,wall_s=20.14)
        fresh_arm = replace(self.arm,wall_s=20.14,sim_s=10.14)
        with self.assertRaisesRegex(CarryFeedbackError,'cylinder feedback exceeds'):
            self.check(fresh_arm,late_pose,(10.14,20.14),20.141)

    def test_recent_receipts_cannot_conceal_lagging_simulation_state(self):
        transported_late = replace(self.pose,producer_s=20.114,wall_s=20.117)
        fresh_arm = replace(self.arm,wall_s=20.118,sim_s=10.13)
        with self.assertRaisesRegex(CarryFeedbackError,'more than 100 ms from the simulation clock'):
            self.check(fresh_arm,transported_late,(10.13,20.118),20.119)

    def test_independent_effort_guard_keeps_one_second_wall_deadline_and_tracking_limit(self):
        sample = {k:[0.]*5 for k in ('position','velocity','wrench','command_position',
                                        'command_velocity','tracking_error')}
        sample.update(arm_stamp=20.,joint_stamp=20.,arm_sim_stamp=10.,joint_sim_stamp=10.)
        self.assertIsNone(EffortPolicy().evaluate(20.99,sample)['stop'])
        self.assertEqual(EffortPolicy().evaluate(21.01,sample)['stop'],
                         'stale arm or projected-wrench feedback')
        sample['tracking_error'][0]=.021
        self.assertEqual(EffortPolicy().evaluate(20.01,sample)['stop'],
                         'arm tracking error exceeds 0.02 rad')


if __name__=='__main__':
    unittest.main()
