"""Regression checks for selectable hardware envelopes and prepared-carry revalidation."""
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '2026-12-01_batch16'))
import one_cycle as w
from runtime_profile import SOURCE, actuator, classify, mass
from robot_arm_control.actuator_profile import LIMITS, VELOCITIES, apply_velocity


class PerformanceTests(unittest.TestCase):
    def test_profiles_change_only_arm_velocity(self):
        reference = actuator(mass(SOURCE.read_text(), 'realistic'), 'provisional')
        for profile, speed in VELOCITIES.items():
            result = apply_velocity(reference, profile)
            expected_name = profile if profile != 'reference' else 'provisional_actuators'
            self.assertEqual(classify(result), expected_name)
            root = ET.fromstring(result)
            for name in LIMITS:
                limit = root.find(f"joint[@name='{name}']/limit")
                self.assertEqual(float(limit.get('velocity')), speed)
                limit.set('velocity', '0.5')
            self.assertEqual(ET.canonicalize(ET.tostring(root, encoding='unicode'), strip_text=True),
                             ET.canonicalize(reference, strip_text=True))

    def test_diagnostics_wrap_boolean_execution_collision_check(self):
        with tempfile.TemporaryDirectory() as directory, \
             patch.object(w.c, 'Check', w.c.Check), patch.object(w.drop, 'ContactCheck', w.drop.ContactCheck):
            w.planning_diagnostics.install(w.c, Path(directory)/'contacts.jsonl', w.drop)
            checker = w.drop.ContactCheck(object(), distance=False)
            self.assertFalse(checker.request.distance)

    def test_prepared_route_reports_success_and_rejects_changed_assumptions(self):
        q = np.zeros(5)
        dest = SimpleNamespace(xyz=(.1, .1, 0.), floor_z_m=.022)
        scene = SimpleNamespace(robot_state=object())
        preview = SimpleNamespace(model=None, distance=True, opening=lambda *_: 1.)
        ik = SimpleNamespace(fk=lambda _: (np.array([.1,.1,.070]), np.array([0.,0.,1.])))
        path = w.p.timed_path([q, q], w.p.ARM, 1.)
        validate = w.drop.Preview.check_prepared_carry
        with patch.object(w.drop, 'ContactCheck', return_value=lambda _: None), \
             patch.object(w.p, 'local_scene'), patch.object(w.p, 'state_at'):
            with self.assertRaisesRegex(w.c.Rejected, 'Measured carry start'):
                validate(preview, scene, ik, q+.003, path, {'release_axis': [0.,0.,1.]}, dest)
            with self.assertRaisesRegex(w.c.Rejected, 'release misses'):
                validate(preview, scene, ik, q, path, {'release_axis': [1.,0.,0.]}, dest)
        class Check:
            def __call__(self, *_):
                pass
            def millimetres(self):
                return 1.
        with patch.object(w.drop, 'ContactCheck', return_value=Check()), \
             patch.object(w.p, 'local_scene'), patch.object(w.p, 'state_at'):
            result = validate(preview, scene, ik, q, path, {'release_axis': [0.,0.,1.]}, dest)
            self.assertTrue(result['full_preview'])
            self.assertEqual(result['reason'], '')


if __name__ == '__main__':
    unittest.main()
