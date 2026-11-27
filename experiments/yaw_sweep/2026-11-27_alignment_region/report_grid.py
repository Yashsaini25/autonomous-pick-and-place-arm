"""Build the grid table and centered-rectangle summaries from preview records."""

import csv
import itertools
import json
import math
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.patches import Patch, Rectangle
import numpy as np


HERE = Path(__file__).resolve().parent
YAWS = (-2.5, -1.56, -4.)
R = tuple(i / 2 for i in range(-6, 7))
A = tuple(range(-3, 4))
CENTER = (.0704613924, .1410042092)
METRICS = ('jaw_yaw_deg', 'relative_yaw_deg', 'pad_angle_deg', 'edge_distance_mm',
           'face', 'heading')


def read_rows():
    rows = []
    for path in sorted(HERE.glob('grid_yaw_*.jsonl')):
        rows.extend(json.loads(line) for line in path.read_text().splitlines())
    keys = [(row['yaw_deg'], row['radial_mm'], row['across_mm']) for row in rows]
    if len(set(keys)) != len(keys) or not set(keys) <= set(itertools.product(YAWS, R, A)):
        raise ValueError('Duplicate or unexpected grid coordinates')
    return rows


def grid_table(rows):
    flat = []
    for row in rows:
        result = {k: row[k] for k in ('yaw_deg', 'radial_mm', 'across_mm', 'x_m', 'y_m',
                                      'aligned_ik', 'full_preview', 'support_footprint_margin_mm')}
        for source in ('selected', 'best_geometry'):
            for metric in METRICS:
                result[f'{source}_{metric}'] = row.get(source, {}).get(metric)
        result['geometry_screen'] = (row['aligned_ik'] and 'best_geometry' in row and
                                     row['best_geometry']['pad_angle_deg'] <= 1.6)
        result['reason'] = row.get('reason', '')
        result['wall_s'] = row['wall_s']
        flat.append(result)
    if flat:
        with (HERE / 'grid.csv').open('w', newline='') as output:
            writer = csv.DictWriter(output, flat[0].keys())
            writer.writeheader()
            writer.writerows(flat)
        with (HERE / 'grid_screen_disagreements.csv').open('w', newline='') as output:
            writer = csv.DictWriter(output, flat[0].keys())
            writer.writeheader()
            writer.writerows(row for row in flat if row['geometry_screen'] != row['full_preview'])


def rectangles(passed):
    """Enumerate inclusive sampled rectangles centered on a sampled point."""
    for i, j in itertools.product(range(len(R)), range(len(A))):
        for nr in range(min(i, len(R) - 1 - i) + 1):
            for na in range(min(j, len(A) - 1 - j) + 1):
                cells = tuple(itertools.product(R[i-nr:i+nr+1], A[j-na:j+na+1]))
                if all(cell in passed for cell in cells):
                    yield R[i], A[j], nr * .5, na, len(cells)


def xy_shift(r, a):
    radius = math.hypot(*CENTER)
    u, v = (p / radius for p in CENTER)
    dx, dy = r * u - a * v, r * v + a * u
    return dict(delta_x_mm=dx, delta_y_mm=dy, translation_mm=math.hypot(dx, dy),
                x_m=CENTER[0] + .001 * dx, y_m=CENTER[1] + .001 * dy)


def metrics(rect):
    if rect is None:
        return None
    r, a, dr, da, count = rect
    return dict(radial_mm=r, across_mm=a, half_radial_mm=dr, half_across_mm=da,
                area_mm2=4 * dr * da, symmetric_margin_mm=min(dr, da),
                sampled_cells=count, **xy_shift(r, a))


def summarize(passed):
    candidates = list(rectangles(passed))
    def ranks(rect):
        r, a, dr, da, count = rect
        return min(dr, da), 4 * dr * da, count, -math.hypot(r, a), -r, -a

    return {
        'largest_rectangle': metrics(max(candidates, default=None,
                                         key=lambda rect: (ranks(rect)[1], *ranks(rect)))),
        'most_symmetric_margin': metrics(max(candidates, default=None, key=ranks)),
        'saved_center_rectangle': metrics(max((c for c in candidates if c[:2] == (0, 0)),
                                              default=None, key=ranks)),
    }


def plot(by_yaw, summaries):
    colors = ['#e9ebef', '#f1a674', '#eed580', '#6baad5', '#4f9d79']
    cmap = ListedColormap(colors)
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.8), sharey=True)
    for ax, yaw in zip(axes, YAWS, strict=True):
        points = by_yaw[yaw]
        def color(point):
            if point is None:
                return 0
            return 1 + int(point['aligned_ik']) + 2 * int(point['full_preview'])

        mask = [[color(points.get((r, a))) for r in R] for a in A]
        ax.imshow(mask, extent=(-3.25, 3.25, -3.5, 3.5), origin='lower', aspect='equal',
                  cmap=cmap, norm=BoundaryNorm(np.arange(-.5, 5.5, 1), len(colors)))
        largest = summaries[str(yaw)]['largest_rectangle']
        if largest and largest['area_mm2']:
            r, a = largest['radial_mm'], largest['across_mm']
            w, h = largest['half_radial_mm'], largest['half_across_mm']
            ax.add_patch(Rectangle((r-w, a-h), 2*w, 2*h, fill=False,
                                   edgecolor='#142739', linewidth=1.4))
        ax.scatter([0], [0], marker='+', color='#0e2440', label='Saved center')
        ax.set(title=f'Cube yaw {yaw:g}°', xlabel='Radial offset (mm)', xticks=R[::2], yticks=A)
    axes[0].set_ylabel('Across offset (mm)')
    labels = ['Unmeasured', 'Neither passes', 'Aligned IK only',
              'Full preview only', 'Both pass']
    fig.legend([Patch(color=color) for color in colors], labels, loc='lower center',
               ncol=len(labels), frameon=False)
    fig.tight_layout(rect=(0, .11, 1, 1))
    fig.savefig(HERE / 'passing_region.svg')
    plt.close(fig)


def main():
    rows = read_rows()
    grid_table(rows)
    by_yaw = {yaw: {} for yaw in YAWS}
    for row in rows:
        by_yaw[row['yaw_deg']][(row['radial_mm'], row['across_mm'])] = row
    masks = {yaw: {cell for cell, record in points.items() if record['full_preview']}
             for yaw, points in by_yaw.items()}
    robust = set.intersection(*masks.values())
    aligned_screen = set.intersection(*[
        {cell for cell, row in by_yaw[yaw].items()
         if row['full_preview'] and row['aligned_ik'] and
         row['best_geometry']['pad_angle_deg'] <= 1.6}
        for yaw in YAWS])
    results = {str(yaw): dict(measured=len(by_yaw[yaw]), full_preview_passed=len(masks[yaw]),
                              aligned_ik_passed=sum(r['aligned_ik'] for r in by_yaw[yaw].values()),
                              **summarize(masks[yaw]))
               for yaw in YAWS}
    results.update(all_yaws=dict(full_preview_passed=len(robust), **summarize(robust)),
                   all_yaws_aligned_screen=dict(full_preview_passed=len(aligned_screen),
                                                **summarize(aligned_screen)),
                   complete=(len(rows) == len(YAWS) * len(R) * len(A)))
    (HERE / 'region_summary.json').write_text(json.dumps(results, indent=2) + '\n')
    plot(by_yaw, results)


if __name__ == '__main__':
    main()
