"""Fail closed when same-iteration data or independent feedback is unavailable."""

from dataclasses import replace
import json
from pathlib import Path
import tarfile
import unittest

import station
from carry_feedback import Arm, CarryFeedbackError, PhysicsAlignment, PhysicsSample
from pipeline_feedback import parse_frame, verify_order


class PhysicsStateTest(unittest.TestCase):
    packet = ('3 7 10000000000 22000000000 1 40 '
              '8000 21999900000 22000100000 2 2 arm 31 0.2 grip 32 0.1 '
              'cyl 91 0.3 0 0 0 0 0 1')

    def setUp(self):
        self.sample = PhysicsSample(7,10.,22.,22.001,(.30,0.,0.),8000,(.20,),(.10,))
        self.arms = [Arm(9.996,22.000,(.20,))]
        self.clock = (10.,22.001)
        self.alignment = PhysicsAlignment()

    def project(self, joints, gripper):
        return (joints[0]+gripper[0],0.,0.)

    def check(self, samples=None, now=22.004, arms=None, clock=None):
        return self.alignment.check(self.arms if arms is None else arms,
                                   [self.sample] if samples is None else samples,now,self.project,
                                   clock=self.clock if clock is None else clock)

    def test_reads_joint_and_object_states_from_same_iteration(self):
        frame = parse_frame(self.packet,22.001)
        self.assertEqual((frame.iteration,frame.robot),(8000,2))
        self.assertEqual(frame.joints,{'arm':(31,.2),'grip':(32,.1)})
        self.assertEqual(frame.poses['cyl'].id,91)
        self.assertLess(frame.pre_s,frame.producer_s)
        self.assertLess(frame.producer_s,frame.collected_s)
        self.check()
        self.assertAlmostEqual(self.alignment.peak_m,0.)

    def test_old_interpolation_failure_can_be_checked_directly(self):
        # Reproduce the second stationary bench's independent ages.
        first = replace(self.sample,sim_s=76.862,producer_s=90.,wall_s=90.0001)
        next_pose = replace(first,sequence=8,iteration=8010,sim_s=76.872,
                            producer_s=90.010,wall_s=90.0101)
        self.check([first],now=90.019,arms=[Arm(76.870,90.0095,(.20,))],
                   clock=(76.874,90.012))
        self.check([first,next_pose],now=90.104,arms=[Arm(76.870,90.010,(.20,))],
                   clock=(76.877,90.016))
        self.assertEqual(self.alignment.last.iteration,8010)

    def test_delay_and_missing_fail_even_with_synchronized_joints(self):
        for data in ([],[replace(self.sample,producer_s=21.890)]):
            with self.assertRaisesRegex(CarryFeedbackError,'100 ms wall freshness'):
                self.check(data)

    def test_out_of_order_or_dropped_frames_fail(self):
        first = parse_frame(self.packet,22.001)
        for wrong in (replace(first,sequence=9,iteration=8010,sim_s=10.01,producer_s=22.01),
                      replace(first,sequence=8,iteration=7999,sim_s=10.01,producer_s=22.01)):
            with self.assertRaises(CarryFeedbackError):
                verify_order(first,wrong)

    def test_attachment_displacement_uses_actual_same_frame_gripper_state(self):
        displaced = replace(self.sample,xyz=(.305,0.,0.))
        with self.assertRaisesRegex(CarryFeedbackError,'more than 4 mm'):
            self.check([displaced])

    def test_historical_gazebo_drop_trips_attachment_gate_when_treated_as_held(self):
        archive = (Path(__file__).resolve().parent.parent/
                   '2026-12-06_presentation_multi_object/evidence.tar.gz')
        with tarfile.open(archive) as evidence:
            rows = map(json.loads,evidence.extractfile('three-sorting/object_01.trace.jsonl'))
            release = [r['cylinder_xyz_m'] for r in rows
                       if r.get('stage')=='open for drop' and r.get('event')=='controller_feedback']
        before,settled = release[0],release[-1]
        # Apply the recorded physical displacement to a synthetic held state.
        # The historical release was intentional and used unsynchronized telemetry.
        displacement = tuple(b-a for a,b in zip(before,settled,strict=True))
        observed = tuple(a+d for a,d in zip(self.sample.xyz,displacement,strict=True))
        with self.assertRaisesRegex(CarryFeedbackError,'more than 4 mm'):
            self.check([replace(self.sample,xyz=observed)])

    def test_clock_pause_shutdown_and_independent_controller_loss(self):
        with self.assertRaisesRegex(CarryFeedbackError,'arm feedback'):
            self.check(arms=[])
        with self.assertRaisesRegex(CarryFeedbackError,'simulation clock'):
            self.check(clock=(9.999,21.900))
        with self.assertRaisesRegex(CarryFeedbackError,'cylinder feedback'):
            self.check(now=22.105,arms=[Arm(10.,22.104,(.20,))],clock=(10.,22.104))

    def test_independently_observed_arm_disagreement_stops(self):
        with self.assertRaisesRegex(CarryFeedbackError,'disagrees'):
            self.check(arms=[Arm(10.,22.001,(.225,))])

    def test_corrupt_sample_is_rejected(self):
        for malformed in (self.packet.replace('grip 32 0.1','grip 32 nan'),
                          self.packet.replace('22000100000','21000100000'),
                          self.packet.rsplit(' ',1)[0]):
            with self.assertRaises(ValueError):
                parse_frame(malformed,22.001)


if __name__=='__main__':
    unittest.main()
