"""Merge new preview rows with the completed Batch 3 map and plot the extension."""

import argparse
import csv
import itertools
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
OLD = HERE.parent / '2026-11-29_open_bins'
sys.path[:0] = [str(OLD), str(HERE.parents[2] / 'scripts')]
import report_drop
import bin_geometry as bins


def failure_stage(row):
    if row['full_preview']:
        return 'pass'
    reason = row.get('reason', '')
    if reason.startswith('Open-bin footprint'):
        return 'fixture collision'
    if 'No tested pose passed' in reason:
        return 'release IK'
    return 'carry or release validation'


def summary_for(rows, layout):
    geometry = [r for r in rows if r['bin_table_gap_mm'] >= 15
                and r.get('saved_start_arm_clearance_lower_bound_mm', 0.) >= 40]
    eligible = [r for r in geometry if r['full_preview']]
    outlines = {id(r): bins.footprint((r['x_m'], r['y_m']),
                                      __import__('math').radians(r.get('bin_yaw_deg', 0.)))
                for r in geometry}
    def gap(a, b):
        return 1000 * bins.planar_gap(outlines[id(a)], outlines[id(b)])
    legal_pairs = [(a, b) for a, b in itertools.combinations(eligible, 2)
                   if gap(a, b) >= 15]
    compatible_triple = None
    for a, b in legal_pairs:
        for c in eligible:
            if c is not a and c is not b and gap(a, c) >= 15 and gap(b, c) >= 15:
                compatible_triple = (a, b, c)
                break
        if compatible_triple:
            break
    geometry_pairs = itertools.combinations(geometry, 2)
    widest = max(geometry_pairs, key=lambda pair: gap(*pair), default=None)
    from collections import Counter
    counts = Counter(failure_stage(r) for r in rows)
    return {
        'grid_points': len(rows),
        'counts': dict(counts),
        'pickup_cap_only_release_ik': sum(r['cap_only'] for r in rows),
        'rows_with_positive_release_ik': sum(r['ik_result'] for r in rows),
        'fixture_and_certified_saved_arm_clearance_sites': len(geometry),
        'widest_geometry_pair': {'gap_mm': gap(*widest),
                                 'polar_sites': [[r['radius_mm'], r['azimuth_deg']] for r in widest]}
                                if widest else None,
        'individual_eligible_sites': len(eligible),
        'passing_compatible_pairs': len(legal_pairs),
        'passing_compatible_triple_exists': compatible_triple is not None,
        'example_compatible_triple': [[r['radius_mm'], r['azimuth_deg']]
                                      for r in compatible_triple] if compatible_triple else None,
        'selected': layout['selected'],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw', type=Path, required=True)
    parser.add_argument('--layout', type=Path, required=True)
    args = parser.parse_args()
    rows = [json.loads(line) for line in args.raw.read_text().splitlines()]
    grid = set(itertools.product(range(100, 231, 5), range(0, 161, 5)))
    if (len(rows) != len(grid) or
            {(r['radius_mm'], r['azimuth_deg']) for r in rows} != grid):
        raise ValueError(f'Expected exactly one row for each of {len(grid)} extended-grid points')
    rows.sort(key=lambda row: (row['radius_mm'], row['azimuth_deg']))
    for row in rows:
        stage = failure_stage(row)
        row['failure_stage'] = '' if stage == 'pass' else stage
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (HERE / 'drop_map_extended.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)
    layout = json.loads(args.layout.read_text())
    summary = summary_for(rows, layout)
    summary['new_points_evaluated'] = 385
    summary['reused_points_from_batch_3'] = 506
    with (HERE / 'drop_summary_extended.json').open('w') as stream:
        json.dump(summary, stream, indent=2)
        stream.write('\n')
    report_drop.plot(rows, summary, HERE / 'drop_map_extended.png')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
