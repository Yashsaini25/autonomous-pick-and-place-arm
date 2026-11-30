"""Build the drop map and bin-layout report from private preview records."""

import argparse
from collections import Counter
import csv
import itertools
import json
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'scripts'))
import bin_geometry as bins
from sorting_layout import load, table_box

GRID = set(itertools.product(range(100, 211, 5), range(15, 121, 5)))
STYLES = {
    'fixture collision': ('#c8cdd3', 'Table overlap'),
    'release IK': ('#be543e', 'Release IK failed'),
    'carry or release validation': ('#9258a2', 'Carry or opening rejected'),
    'pass': ('#2c78ac', 'Private drop preview passed'),
    'eligible': ('#008456', 'Pass with fixture and arm clearance'),
}


def outline(row):
    return bins.footprint((row['x_m'], row['y_m']), math.radians(row.get('bin_yaw_deg', 0.)))


def gap(first, second):
    return 1000 * bins.planar_gap(outline(first), outline(second))


def report(rows, layout):
    geometry = [r for r in rows if r['bin_table_gap_mm'] >= 15
                and r.get('saved_start_arm_clearance_lower_bound_mm', 0.) >= 40]
    eligible = [r for r in geometry if r['full_preview']]
    pairs = list(itertools.combinations(eligible, 2))
    legal_pairs = [p for p in pairs if gap(*p) >= 15]
    triples = [group for group in itertools.combinations(eligible, 3)
               if min(gap(*pair) for pair in itertools.combinations(group, 2)) >= 15]
    geometry_pairs = list(itertools.combinations(geometry, 2))
    widest = max(geometry_pairs, key=lambda pair: gap(*pair), default=None)
    return {
        'grid_points': len(rows),
        'counts': dict(Counter(r['failure_stage'] or 'pass' for r in rows)),
        'pickup_cap_only_release_ik': sum(r['cap_only'] for r in rows),
        'rows_with_positive_release_ik': sum(r['ik_result'] for r in rows),
        'fixture_and_certified_saved_arm_clearance_sites': len(geometry),
        'widest_geometry_pair': {'gap_mm': gap(*widest),
                                 'polar_sites': [[r['radius_mm'], r['azimuth_deg']] for r in widest]}
                                if widest else None,
        'individual_eligible_sites': len(eligible),
        'passing_compatible_pairs': len(legal_pairs),
        'passing_compatible_triples': len(triples),
        'selected': layout['selected'],
    }


def plot(rows, summary, output):
    conf = load()
    fig, ax = plt.subplots(figsize=(8.5, 7), layout='constrained')
    for key, (color, label) in STYLES.items():
        def classification(row):
            if (row['full_preview'] and row['bin_table_gap_mm'] >= 15 and
                    row.get('saved_start_arm_clearance_lower_bound_mm', 0.) >= 40):
                return 'eligible'
            return row['failure_stage'] or 'pass'
        points = [r for r in rows if classification(r) == key]
        if points:
            ax.scatter([r['x_m']*1000 for r in points], [r['y_m']*1000 for r in points],
                       s=18, color=color, label=f'{label} ({len(points)})', zorder=2)
    table = bins.rectangle(*table_box(conf))
    for outline_, label, color in [(table, 'Pick table', '#424a52')] + [
        (outline(row), f'{color.title()} bin', color)
        for row, color in zip(summary['selected'], bins.PALETTE)]:
        closed = (*outline_, outline_[0])
        ax.plot([x*1000 for x, _ in closed], [y*1000 for _, y in closed],
                color=color, linewidth=1.5, label=label, zorder=3)
    ax.scatter([155 * .422618262], [155 * .906307787], marker='*', s=105,
               color='#ba870f', label='Reference pickup', zorder=4)
    ax.set(xlabel='World X (mm)', ylabel='World Y (mm)', aspect='equal',
           title='Open-bin drop preview at carry height')
    ax.grid(alpha=.2)
    ax.legend(loc='upper left', fontsize=8)
    fig.savefig(output, dpi=180)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--layout', type=Path, required=True)
    args = parser.parse_args()
    rows = [json.loads(line) for line in args.input.read_text().splitlines()]
    if len(rows) != len(GRID) or {(r['radius_mm'], r['azimuth_deg']) for r in rows} != GRID:
        raise ValueError('Expected exactly one private preview record for every grid point')
    rows.sort(key=lambda r: (r['radius_mm'], r['azimuth_deg']))
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with (HERE / 'drop_map.csv').open('w', newline='') as output:
        writer = csv.DictWriter(output, fields)
        writer.writeheader()
        writer.writerows(rows)
    summary = report(rows, json.loads(args.layout.read_text()))
    serialized = json.dumps(summary, indent=2) + '\n'
    (HERE / 'drop_summary.json').write_text(serialized)
    plot(rows, summary, HERE / 'drop_map.png')
    print(serialized, end='')


if __name__ == '__main__':
    main()
