"""Regression coverage for the selected Gazebo reader and carry replay."""

from dataclasses import replace
import json
from pathlib import Path
import tarfile
import unittest

import station  # Loads the existing simulator import paths.
from carry_feedback import Alignment, Arm, CarryFeedbackError, Cylinder
from pipeline_feedback import parse_frame, verify_order


class PipelineFeedbackTest(unittest.TestCase):
    def test_native_packet_preserves_source_entity_and_timestamps(self):
        frame = parse_frame('1 7 10000000000 22000000000 19 1496 cyl 91 1 2 3 0 0 0 1',22.001)
        self.assertEqual((frame.source,frame.sequence,frame.sim_s,frame.producer_s),(1,7,10.,22.))
        self.assertEqual(frame.poses['cyl'].id,91)
        self.assertEqual(frame.poses['cyl'].position.z,3.)

    def test_native_packet_rejects_gaps_and_out_of_order_samples(self):
        first = parse_frame('1 7 10000000000 22000000000 19 1496 cyl 91 1 2 3 0 0 0 1',22.001)
        for successor in (replace(first,sequence=9,sim_s=10.01),
                          replace(first,sequence=8,sim_s=9.99)):
            with self.assertRaises(CarryFeedbackError):
                verify_order(first,successor)

    def test_invalid_orientation_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'quaternion'):
            parse_frame('1 7 10000000000 22000000000 19 1496 cyl 91 1 2 3 0 0 0 0',22.001)

    def test_archived_synchronized_comparisons_retain_small_attachment_error(self):
        archive = Path(__file__).with_name('aligned-carry-evidence.tar.gz')
        with tarfile.open(archive) as evidence:
            data = json.load(evidence.extractfile('qualification/object_01.carry-feedback.json'))
        alignment = Alignment()
        for row in data['comparisons']:
            pose = Cylinder(row['sequence'],row['pose_sim_s'],row['pose_producer_monotonic_s'],
                            row['pose_received_monotonic_s'],tuple(row['observed_xyz_m']))
            # The archive retains the interpolated joints and original bracket
            # stamps. Feed this exact matched joint row to replay the gate.
            arm = Arm(row['pose_sim_s'],row['latest_arm_received_monotonic_s'],
                      tuple(row['arm_joints_rad']))
            alignment.check([arm],[pose],row['checked_monotonic_s'],lambda _: row['expected_xyz_m'],
                            clock=row['clock'])
        self.assertEqual(len(alignment.rows),147)
        self.assertAlmostEqual(1000*alignment.peak_m,data['peak_mm'])


if __name__ == '__main__':
    unittest.main()
