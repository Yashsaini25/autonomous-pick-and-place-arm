"""Replay the archived sample sets against the read-only geometry API."""

import csv
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import grasp_query
from robot_arm_control.run_saved_pick import PICK_CENTER


HERE = Path(__file__).resolve().parent
ARCHIVE = HERE.parent
PRIOR = '2026-11-26_radial_and_forced_heading'


def csv_rows(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def summary(folder, name='summary.json'):
    return json.loads((ARCHIVE / folder / name).read_text())['rows']


def measured_outcome(row):
    if row['outcome'] == 'not started':
        return None
    if row['outcome'] == 'stopped':
        if row.get('first_rise_mm') is None:
            return None
        if row['first_rise_mm'] >= 1:
            raise ValueError('Check the measured first-lift result for this interrupted case')
    return row['outcome'] == 'pass'


def replay_case(group, case, x, y, yaw, observed, aligned_expected):
    passed, reason = grasp_query.graspable(x, y, yaw)
    aligned, candidate = grasp_query._evaluate(x, y, yaw)
    predicted_yaw = grasp_query.jaw_yaw_for(x, y, yaw)
    if predicted_yaw != (candidate.metrics['jaw_axis_yaw'] if candidate else None):
        raise AssertionError('Yaw API and candidate evaluator disagree')
    if passed != (aligned and candidate is not None and
                  candidate.pad_angle <= grasp_query.PAD_ANGLE_LIMIT_DEG):
        raise AssertionError('graspable did not enforce its two gates')
    return dict(group=group, case=case, x_m=x, y_m=y, cube_yaw_deg=yaw,
                aligned_recorded=aligned_expected, aligned_replayed=aligned,
                aligned_mismatch=aligned != aligned_expected, jaw_yaw_deg=predicted_yaw,
                pad_angle_deg=candidate.pad_angle if candidate else None,
                edge_distance_mm=candidate.edge_distance if candidate else None,
                predicted=passed, recorded=observed,
                outcome_comparison=('unobserved' if observed is None else
                                    'match' if passed == observed else 'mismatch'),
                reason=reason)


def xy_for(jitter):
    return tuple(PICK_CENTER[i] + .001 * float(jitter[key])
                 for i, key in enumerate(('dx_mm', 'dy_mm')))


def historical_replay():
    batch = summary('2026-11-24_measured_jitter_batch', 'batch_summary.json')
    first = {str(row['cycle']): row['pick_success'] for row in batch}
    follow = {str(row['cycle']): measured_outcome(row)
              for row in summary('2026-11-26_jitter_yaw_offset_followup')}
    controls = {str(row['case']): measured_outcome(row)
                for row in summary('2026-11-26_corner_heading_diagnosis')}
    expected = {'2026-11-24_jitter_batch_preflight': first,
                '2026-11-26_jitter_yaw_offset_followup': follow,
                '2026-11-26_corner_heading_diagnosis': controls}
    for geometry in csv_rows(ARCHIVE / PRIOR / 'historical_aligned_ik.csv'):
        folder, case = geometry['batch'], geometry['case']
        case_id = f'{folder}/{case}'
        yield replay_case('historical pick', case_id, *xy_for(geometry),
                          float(geometry['yaw_deg']), expected[folder][case],
                          geometry['ik'] == 'PASS')


def radial_replay():
    radius = math.hypot(*PICK_CENTER[:2])
    radial_axis = tuple(p / radius for p in PICK_CENTER[:2])
    for record in csv_rows(ARCHIVE / PRIOR / 'radial_sweep.csv'):
        xy = tuple(unit * float(record['radius_mm']) / 1000 for unit in radial_axis)
        case = f"{record['yaw_deg']} deg / {record['radius_mm']} mm"
        replay = replay_case('archived radial preview', case, *xy, float(record['yaw_deg']),
                             record['any_full_preview_pass'] == 'True',
                             record['aligned_ik'] == 'PASS')
        replay['recorded_preview_reason'] = record['rejection']
        yield replay


def forced_replay():
    # The API remains automatic; record which tried heading produced the
    # outcome instead of substituting the forced heading into this API.
    for row in summary(PRIOR):
        replay = replay_case('forced pick', row['case'], *xy_for(row),
                             float(row['target_yaw_deg']), measured_outcome(row), False)
        replay['forced_relative_yaw_deg'] = float(row['forced_relative_yaw_deg'])
        replay['measured_max_pad_angle_deg'] = row['max_pad_angle_deg']
        yield replay


def write_report(rows):
    (HERE / 'replay_outcomes.json').write_text(json.dumps(rows, indent=2, allow_nan=False) + '\n')
    columns = ('group', 'case', 'cube_yaw_deg', 'predicted', 'recorded', 'reason',
               'aligned_recorded', 'aligned_replayed', 'recorded_preview_reason')
    with (HERE / 'replay_mismatches.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, columns, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(row for row in rows if row['aligned_mismatch'] or
                         row['outcome_comparison'] == 'mismatch')


class GraspQueryReplay(unittest.TestCase):
    def test_historical(self):
        rows = list(historical_replay())
        self.assertEqual(len(rows), 20)
        self.assertEqual(sum(row['recorded'] is None for row in rows), 3)
        self.assertTrue(all(not row['aligned_mismatch'] for row in rows))

    def test_radial(self):
        rows = list(radial_replay())
        self.assertEqual(len(rows), 62)
        self.assertTrue(all(not row['aligned_mismatch'] for row in rows))

    def test_new_grid_screen(self):
        # The plan-only sweep already evaluated the planner's candidate
        # generator per point. Replay the gate on those saved metrics.
        grid = csv_rows(HERE / 'grid.csv')
        self.assertEqual(len(grid), 273)
        disagreements = set()
        for row in grid:
            angle = row['best_geometry_pad_angle_deg']
            candidate = SimpleNamespace(pad_angle=float(angle)) if angle else None
            passed, _ = grasp_query._screen(row['aligned_ik'] == 'True', candidate)
            self.assertEqual(passed, row['geometry_screen'] == 'True')
            if passed != (row['full_preview'] == 'True'):
                disagreements.add((row['yaw_deg'], row['radial_mm'], row['across_mm']))
        recorded = csv_rows(HERE / 'grid_screen_disagreements.csv')
        self.assertEqual(disagreements,
                         {(r['yaw_deg'], r['radial_mm'], r['across_mm']) for r in recorded})

    def test_forced(self):
        rows = list(forced_replay())
        self.assertEqual(len(rows), 3)
        self.assertTrue(all(not row['predicted'] for row in rows))
        self.assertTrue(all(row['reason'] == 'aligned IK failed' for row in rows))

    def test_nonfinite_input(self):
        with self.assertRaises(ValueError):
            grasp_query.graspable(float('nan'), .14, -2.5)

    def test_pad_angle_boundary(self):
        for angle, expected in ((1.6, True), (1.6001, False)):
            with self.subTest(angle=angle), patch.object(
                    grasp_query, '_evaluate', return_value=(True, SimpleNamespace(pad_angle=angle))):
                passed, reason = grasp_query.graspable(*PICK_CENTER[:2], -2.5)
                self.assertEqual(passed, expected)
                self.assertIn('passed' if expected else 'exceeds', reason)


if __name__ == '__main__':
    if sys.argv[1:] == ['--report']:
        write_report([*historical_replay(), *radial_replay(), *forced_replay()])
        unittest.main(argv=[sys.argv[0]], verbosity=2)
    else:
        unittest.main()
