"""Replay geometry, contact outcomes, plan previews and the saved yaw sweep."""

import collections
import csv
from dataclasses import asdict
import json
import math
from multiprocessing import get_context
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import grasp_query as query
from robot_arm_control.run_saved_pick import PICK_CENTER


HERE = Path(__file__).resolve().parent
ARCHIVE = HERE.parent
PRIOR = '2026-11-26_radial_and_forced_heading'
YAW_GRID = (-2.5, -1.56, -4.0)
RADIAL_GRID = tuple(i / 2 for i in range(-6, 7))
ACROSS_GRID = tuple(range(-3, 4))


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


def xy_for(jitter):
    return tuple(PICK_CENTER[i] + .001 * float(jitter[key])
                 for i, key in enumerate(('dx_mm', 'dy_mm')))


def historical_cases():
    batch = summary('2026-11-24_measured_jitter_batch', 'batch_summary.json')
    followup = '2026-11-26_jitter_yaw_offset_followup'
    prior_geometry = json.loads((ARCHIVE / followup / 'prior_batch_geometry.json').read_text())
    by_cycle = {str(row['cycle']): row for row in prior_geometry['actual']}
    first = {str(row['cycle']): (row['pick_success'], by_cycle[str(row['cycle'])]) for row in batch}
    follow = {str(row['cycle']): (measured_outcome(row), row) for row in summary(followup)}
    controls = {str(row['case']): (measured_outcome(row), row)
                for row in summary('2026-11-26_corner_heading_diagnosis')}
    expected = {'2026-11-24_jitter_batch_preflight': first,
                '2026-11-26_jitter_yaw_offset_followup': follow,
                '2026-11-26_corner_heading_diagnosis': controls}
    for row in csv_rows(ARCHIVE / PRIOR / 'historical_aligned_ik.csv'):
        folder, case = row['batch'], row['case']
        observed, measured = expected[folder][case]
        yield dict(group='historical pick', case=f'{folder}/{case}', xy=xy_for(row),
                   yaw=float(row['yaw_deg']), recorded=observed,
                   recorded_relative_yaw_deg=measured.get('relative_yaw_deg', measured.get('relative_yaw')),
                   recorded_pad_angle_deg=measured.get('max_pad_angle_deg', measured.get('max_pad_angle')))


def radial_cases():
    radius = math.hypot(*PICK_CENTER[:2])
    unit = tuple(p / radius for p in PICK_CENTER[:2])
    for row in csv_rows(ARCHIVE / PRIOR / 'radial_sweep.csv'):
        xy = tuple(component * float(row['radius_mm']) / 1000 for component in unit)
        yield dict(group='archived aligned radial preview',
                   case=f"{row['yaw_deg']} deg / {row['radius_mm']} mm", xy=xy,
                   yaw=float(row['yaw_deg']), recorded=row['any_full_preview_pass'] == 'True',
                   recorded_failure_reason=row['rejection'])


def forced_cases():
    for row in summary(PRIOR):
        yield dict(group='forced pick', case=row['case'], xy=xy_for(row),
                   yaw=float(row['target_yaw_deg']), recorded=measured_outcome(row),
                   forced_relative_yaw_deg=float(row['forced_relative_yaw_deg']),
                   recorded_relative_yaw_deg=row['relative_yaw_deg'],
                   recorded_pad_angle_deg=row['max_pad_angle_deg'])


def grid_cases():
    for row in csv_rows(HERE / 'grid.csv'):
        r, a = float(row['radial_mm']), float(row['across_mm'])
        yield dict(group='archived grid preview', case=f'R={r:g}, A={a:g}',
                   xy=(float(row['x_m']), float(row['y_m'])), yaw=float(row['yaw_deg']),
                   recorded=row['full_preview'] == 'True', radial_mm=r, across_mm=a,
                   recorded_failure_reason=row['reason'],
                   recorded_relative_yaw_deg=row['selected_relative_yaw_deg'] or None,
                   recorded_pad_angle_deg=row['selected_pad_angle_deg'] or None)


def yaw_cases():
    for half in range(-12, 5):
        yield dict(group='saved-center yaw sweep', case=f'{half/2:g} deg',
                   xy=PICK_CENTER[:2], yaw=half/2, recorded=None)


def mismatch_cause(row, arm, support):
    if not arm:
        return f'local geometry gate rejected, {arm.reason}'
    if not support:
        return 'support footprint'
    if row['group'] == 'archived aligned radial preview':
        return f"archive required aligned full path, {row['recorded_failure_reason']}"
    if row['group'] == 'archived grid preview':
        return f"full path beyond grasp states, {row['recorded_failure_reason']}"
    measured_angle = row.get('recorded_pad_angle_deg')
    if measured_angle is not None and float(measured_angle) > query.PAD_ANGLE_LIMIT_DEG:
        return 'measured trial used a different heading above the pad-angle limit'
    return 'measured lift failed despite predicted usable grasp states'


def replay(row):
    pose = (*row['xy'], row['yaw'])
    automatic = query.graspable(*pose)
    arm = (query._evaluate(*pose, row['forced_relative_yaw_deg'])
           if 'forced_relative_yaw_deg' in row else automatic)
    support = query.pick_site(*pose)
    combined = bool(arm and support)
    if automatic:
        assert query.jaw_yaw_for(*pose) == automatic.jaw_yaw_deg
    if arm:
        assert arm.pad_angle_deg <= query.PAD_ANGLE_LIMIT_DEG
    return row | {'arm': asdict(arm), 'support': asdict(support), 'combined': combined,
                  'automatic': asdict(automatic)}


def rectangles(mask, center=None):
    """Rank complete symmetric sampled rectangles centered on sampled points."""
    best = None
    for i, r in enumerate(RADIAL_GRID):
        for j, a in enumerate(ACROSS_GRID):
            if center is not None and (r, a) != center:
                continue
            for nr in range(min(i, len(RADIAL_GRID) - 1 - i) + 1):
                for na in range(min(j, len(ACROSS_GRID) - 1 - j) + 1):
                    if not all((x, y) in mask for x in RADIAL_GRID[i-nr:i+nr+1]
                               for y in ACROSS_GRID[j-na:j+na+1]):
                        continue
                    dr, da = nr * .5, na
                    rank = (4*dr*da, min(dr, da), -math.hypot(r, a), -r, -a)
                    if best is None or rank > best[0]:
                        best = (rank, dict(center_radial_mm=r, center_across_mm=a,
                                           half_radial_mm=dr, half_across_mm=da,
                                           area_mm2=4*dr*da, cells=(2*nr+1)*(2*na+1)))
    return None if best is None else best[1]


def map_results(rows):
    grid = [row for row in rows if row['group'] == 'archived grid preview']
    result = {}
    for mode in ('arm', 'combined'):
        masks = {}
        for yaw in YAW_GRID:
            masks[yaw] = {(row['radial_mm'], row['across_mm']) for row in grid
                          if row['yaw'] == yaw and
                          (row['arm']['passed'] if mode == 'arm' else row['combined'])}
        masks['all yaws'] = set.intersection(*masks.values())
        result[mode] = {yaw: dict(passing_cells=len(mask), rectangle=rectangles(mask),
                                 saved_center_rectangle=rectangles(mask, (0, 0)),
                                 rows=[''.join('+' if (r, a) in mask else '.' for r in RADIAL_GRID)
                                       for a in reversed(ACROSS_GRID)])
                        for yaw, mask in masks.items()}
    return result


class GraspQueryTest(unittest.TestCase):
    def test_case_coverage(self):
        historic = list(historical_cases())
        self.assertEqual(len(historic), 20)
        self.assertEqual(sum(row['recorded'] is None for row in historic), 3)
        self.assertEqual(len(list(radial_cases())), 62)
        self.assertEqual(len(list(forced_cases())), 3)
        grid = {(row['yaw'], row['radial_mm'], row['across_mm']) for row in grid_cases()}
        self.assertEqual(len(grid), 273)
        self.assertEqual(len(list(yaw_cases())), 17)

    def test_support_is_independent(self):
        self.assertTrue(query.pick_site(*PICK_CENTER[:2], -2.5))
        self.assertFalse(query.pick_site(PICK_CENTER[0] + .003, PICK_CENTER[1], -2.5))

    def test_nonfinite_input(self):
        with self.assertRaises(ValueError):
            query.graspable(float('nan'), .14, -2.5)

    def test_alternate_heading_and_pad_boundary(self):
        rejected = SimpleNamespace(rank=(9,), pad_angle=1.6001, edge_distance=9.,
                                   metrics={'jaw_axis_yaw': -2.5})
        alternate = SimpleNamespace(rank=(8,), pad_angle=1.6, edge_distance=8.,
                                    metrics={'jaw_axis_yaw': -4.})
        with patch.object(query, '_inputs', return_value=(None, None, None, None)), \
             patch.object(query, '_generate', return_value=[object()]), \
             patch.object(query, '_balanced', return_value=[rejected, alternate]), \
             patch.object(query, '_grasp_scenes', return_value=(None, None)), \
             patch.object(query, '_grasp_collision', return_value=None) as collision:
            evaluate = query._evaluate.__wrapped__
            result = evaluate(*PICK_CENTER[:2], -2.5)
            self.assertTrue(result)
            self.assertEqual(result.relative_yaw_deg, 1.5)
            self.assertEqual(result.pad_angle_deg, 1.6)
            collision.return_value = 'contact grasp state collides'
            self.assertFalse(evaluate(*PICK_CENTER[:2], -2.5))


def run_report(output, workers=3, *, init=None):
    output.mkdir(parents=True, exist_ok=True)
    cases = [*yaw_cases(), *forced_cases(), *historical_cases(), *radial_cases(), *grid_cases()]
    raw = output / 'replay.jsonl'
    completed = {}
    if raw.exists():
        for line in raw.read_text().splitlines():
            row = json.loads(line)
            completed[row['group'], row['case'], row['yaw']] = row
    todo = [row for row in cases if (row['group'], row['case'], row['yaw']) not in completed]
    counts = collections.Counter(row['group'] for row in completed.values())
    with raw.open('a', buffering=1) as stream, get_context('spawn').Pool(workers, initializer=init) as pool:
        for row in pool.imap_unordered(replay, todo):
            key = row['group'], row['case'], row['yaw']
            completed[key] = row
            counts[row['group']] += 1
            stream.write(json.dumps(row, allow_nan=False) + '\n')
            if counts[row['group']] == 1 or counts[row['group']] % 5 == 0:
                print(row['group'], counts[row['group']], flush=True)
    rows = [completed[row['group'], row['case'], row['yaw']] | row for row in cases]
    (output / 'maps.json').write_text(json.dumps(map_results(rows), indent=2) + '\n')
    with (output / 'mismatches.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('check', 'group', 'case', 'yaw_deg', 'x_m', 'y_m', 'prediction', 'observed', 'cause'))
        for row in rows:
            if row['recorded'] is None:
                continue
            arm = query.GraspResult(**row['arm'])
            support = query.SupportResult(**row['support'])
            cause = mismatch_cause(row, arm, support)
            for check, prediction in (('arm states', arm.passed), ('arm and support', row['combined'])):
                if prediction != row['recorded']:
                    writer.writerow((check, row['group'], row['case'], row['yaw'], *row['xy'],
                                     prediction, row['recorded'], cause))
            if row['group'] == 'forced pick':
                automatic = row['automatic']['passed'] and support.passed
                if automatic != row['recorded']:
                    writer.writerow(('automatic headings', row['group'], row['case'], row['yaw'], *row['xy'],
                                     automatic, row['recorded'],
                                     'archived forced heading is outside the automatic candidate set'))
    return rows


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--report':
        run_report(Path(sys.argv[2]))
    else:
        unittest.main()
