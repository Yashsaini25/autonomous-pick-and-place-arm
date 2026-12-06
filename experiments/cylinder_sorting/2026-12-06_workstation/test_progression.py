"""Verify phase decoding and separate calculation time from unavailable time."""

from io import BytesIO
import unittest

from analyze_progression import analyze, samples
from capture_progression import RECEIPT, STEP


class ProgressionTest(unittest.TestCase):
    def packet(self, late=False, lost=False):
        rows = []
        for index in range(10):
            iteration = index+1+(1 if lost and index>=5 else 0)
            base = 100_000_000+iteration*1_000_000+(110_000_000 if late and index>=5 else 0)
            rows.append(STEP.pack(iteration,iteration*1_000_000,base,base+50_000,
                                  base+150_000,1000,101000,base+180_000))
        return RECEIPT.pack(300_000_000)+b''.join(rows)

    def test_late_update_is_separate_from_time_in_the_physics_phase(self):
        result = analyze(list(samples(BytesIO(self.packet(late=True)))))
        self.assertEqual(result['gaps_over_100ms'],1)
        self.assertAlmostEqual(result['phases_ms']['physics_cpu']['maximum'],.1)
        self.assertEqual(result['slow_steps'][0]['dominant'],'post_to_next_pre')
        self.assertAlmostEqual(result['slow_steps'][0]['wall_ms'],111.)

    def test_missing_iteration_is_reported_separately(self):
        result = analyze(list(samples(BytesIO(self.packet(lost=True)))))
        self.assertEqual(result['lost_iterations'],1)
        self.assertAlmostEqual(result['phases_ms']['step_interval']['maximum'],1.)

    def test_truncated_batch_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'partial batch'):
            list(samples(BytesIO(self.packet()[:-1])))


if __name__=='__main__':
    unittest.main()
