"""Exercise carry timing, missing feedback and physical attachment errors."""

import json
from pathlib import Path
import tarfile
import unittest

from carry_feedback import Alignment, Arm, CarryFeedbackError, Cylinder, interpolate


class CarryFeedbackTest(unittest.TestCase):
    def check(self, alignment, poses, *, now=20.05, arms=None):
        if arms is None:
            arms = [Arm(10.,20.,(0.,)), Arm(10.04,20.04,(.008,))]
        alignment.check(arms, poses, now, lambda q: (q[0],0.,0.))

    def test_interpolated_pose_is_contained(self):
        window = Alignment()
        self.check(window,[Cylinder(1,10.02,20.021,20.022,(.004,0.,0.))])
        self.assertAlmostEqual(window.peak_m,0.,places=10)

    def test_delayed_and_missing_feedback_stop(self):
        for samples in ([], [Cylinder(1,9.8,20.025,20.04,(0.,0.,0.))],
                        [Cylinder(1,10.02,19.94,20.04,(.004,0.,0.))]):
            with self.subTest(samples=samples):
                with self.assertRaises(CarryFeedbackError):
                    self.check(Alignment(),samples)

    def test_no_extrapolation_or_excessive_bracket(self):
        history = [Arm(10.,20.,(0.,)), Arm(10.08,20.04,(.008,))]
        for stamp in (9.99,10.03,10.09):
            with self.subTest(stamp=stamp):
                with self.assertRaises(CarryFeedbackError):
                    interpolate(history,stamp)

    def test_actual_slip_rejected_at_matching_time(self):
        window = Alignment()
        with self.assertRaisesRegex(CarryFeedbackError,'more than 4 mm'):
            self.check(window,[Cylinder(1,10.02,20.021,20.022,(.009,0.,0.))])
        self.assertAlmostEqual(window.peak_m,.005)

    def test_newer_unpaired_pose_requires_recent_pair(self):
        window = Alignment()
        first = Cylinder(1,10.02,20.021,20.022,(.004,0.,0.))
        self.check(window,[first])
        next_pose = Cylinder(2,10.045,20.046,20.047,(.009,0.,0.))
        self.check(window,[first,next_pose])
        self.assertEqual(window.last,first)
        self.check(window,[first,next_pose],now=20.06,arms=[
            Arm(10.,20.,(0.,)), Arm(10.04,20.04,(.008,)), Arm(10.05,20.05,(.010,))])
        self.assertEqual(window.last,next_pose)
        with self.assertRaises(CarryFeedbackError):
            self.check(window,[first,next_pose],now=20.16,arms=[Arm(10.12,20.15,(.024,))])

    def test_dropped_pose_stops_even_after_fresh_data(self):
        window=Alignment()
        first=Cylinder(1,10.02,20.021,20.022,(.004,0.,0.))
        self.check(window,[first])
        with self.assertRaisesRegex(CarryFeedbackError,'dropped'):
            self.check(window,[first,Cylinder(3,10.03,20.031,20.032,(.006,0.,0.))])

    def test_two_delayed_streams_cannot_pass_by_agreeing(self):
        pose=Cylinder(1,10.02,20.021,20.022,(.004,0.,0.))
        arms=[Arm(10.,20.,(0.,)),Arm(10.04,20.04,(.008,))]
        with self.assertRaisesRegex(CarryFeedbackError,'simulation clock'):
            Alignment().check(arms,[pose],20.05,lambda q:(q[0],0.,0.),clock=(10.2,20.05))

    def test_newest_pose_cannot_hide_a_stale_pending_observation(self):
        window = Alignment()
        first = Cylinder(1,10.02,20.021,20.022,(.004,0.,0.))
        self.check(window,[first])
        delayed = Cylinder(2,10.05,20.043,20.12,(.010,0.,0.))
        latest = Cylinder(3,10.06,20.149,20.150,(.012,0.,0.))
        arms = [Arm(10.04,20.13,(.008,)),Arm(10.07,20.15,(.014,))]
        with self.assertRaisesRegex(CarryFeedbackError,'producer 108.00 ms'):
            self.check(window,[first,delayed,latest],now=20.151,arms=arms)

    def test_recorded_carry_pairs_are_rejected_as_stale(self):
        archive = Path(__file__).with_name('early-dispatch-evidence.tar.gz')
        with tarfile.open(archive) as evidence:
            trace = [json.loads(line) for line in
                     evidence.extractfile('qualification/object_01.trace.jsonl')]
        carry = [row for row in trace if row.get('stage')=='free-space carry'
                 and row.get('event')=='controller_feedback']
        self.assertEqual(len(carry),28)
        for seq,row in enumerate(carry,1):
            now=row['wall_monotonic_s']
            arm=Arm(row['controller_sim_stamp'],now,tuple(row['actual_rad']))
            pose=Cylinder(seq,row['sim_stamp'],now,now,tuple(row['cylinder_xyz_m']))
            with self.assertRaisesRegex(CarryFeedbackError,'simulation time'):
                Alignment().check([arm],[pose],now,lambda q:row['cylinder_xyz_m'])


if __name__=='__main__':
    unittest.main()
