"""Export the cylinder study and select a sampled arc band."""

from collections import Counter
import csv
import json
import math

import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
import numpy as np

import cylinder_preview as c

FIELDS = (
    'radius_mm azimuth_deg x_m y_m ik_result best_jaw_yaw_deg joint_2_deg ik_residual_mm '
    'cap_only uncapped_joint_2_deg uncapped_residual_mm first_gap_finger_1_mm first_gap_finger_2_mm '
    'closure_gap_finger_1_mm closure_gap_finger_2_mm first_contact_opening closure_opening '
    'midpoint_toward_finger_1_mm minimum_transit_descent_clearance_mm '
    'minimum_nonallowed_closure_clearance_mm minimum_nonallowed_lift_clearance_mm '
    'minimum_initial_table_gap_mm minimum_extra_table_gap_mm table_block_separation_mm '
    'full_preview failure_stage reason'
).split()


def place_fixture(x, y):
    block = c.shape(c.DEST, (x, y, c.TOP/2), c.SolidPrimitive.BOX, c.BASKET_SIZE)
    table = c.table()
    separation = c.P.box_separation(
        c.P.pose_transform(table.pose), np.array(table.primitives[0].dimensions) / 2,
        c.P.pose_transform(block.pose), np.array(c.BASKET_SIZE) / 2)
    return separation


def place_rows():
    """Reject each basket that penetrates the retained private pick table."""
    rows = {}
    for radius, azimuth, x, y in c.points():
        separation = place_fixture(x, y)
        if separation >= 0:
            raise RuntimeError('A non-intersecting place point requires a path preview')
        rows[radius, azimuth] = dict(
            radius_mm=radius, azimuth_deg=azimuth, x_m=x, y_m=y, full_preview=False,
            failure_stage='fixture collision', table_block_separation_mm=1000*separation,
            reason='Basket block intersects the retained pick table before planning')
    return rows


def export(name, rows):
    with (c.HERE / f'{name}_map.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS, lineterminator='\n')
        writer.writeheader()
        for key in sorted(rows):
            writer.writerow({k: v for k, v in rows[key].items() if k in FIELDS})


def plot(name, rows, region=None):
    colors = {
        'pass': '#3b8e6b', 'reach': '#8c9bab', 'IK cap': '#8a65bd',
        'contact balance': '#e4a867', 'fixture collision': '#a94f51',
        'pre-close': '#bc5c62', '40 mm descent': '#cb6e63',
        'closure': '#ca9175', 'initial 5 mm lift': '#266d91',
        'extra 20 mm lift': '#3ca0ad', 'MoveIt transit': '#bf9c36',
        'not evaluated': '#eeeeee',
    }
    radii, angles = np.array(tuple(c.RADII_MM)), np.array(tuple(c.AZIMUTHS))
    values = []
    used = set()
    for radius in radii:
        values.append([])
        for angle in angles:
            row = rows.get((radius, angle))
            result = ('not evaluated' if row is None else
                      'pass' if row['full_preview'] else row['failure_stage'])
            used.add(result)
            values[-1].append(tuple(colors).index(result))
    r, theta = np.meshgrid(np.r_[radii - 2.5, radii[-1] + 2.5],
                           np.radians(np.r_[angles - 2.5, angles[-1] + 2.5]), indexing='ij')
    fig, ax = plt.subplots(figsize=(8, 6))
    ax.pcolormesh(r*np.cos(theta), r*np.sin(theta), values,
                  cmap=ListedColormap(tuple(colors.values())), vmin=-.5, vmax=len(colors)-.5)
    ax.set(xlabel='World X (mm)', ylabel='World Y (mm)', aspect='equal',
           title=f'Cylinder {name} preview at 5 mm radial and 5° azimuth steps')
    if region:
        angle = np.linspace(*np.radians(region['azimuth_deg']), 100)
        r0, r1 = region['radius_mm']
        theta = np.r_[angle, angle[::-1], angle[0]]
        rho = np.r_[np.full_like(angle, r0), np.full_like(angle, r1), r0]
        ax.plot(rho*np.cos(theta), rho*np.sin(theta), color='#172738', lw=1.6)
    ax.legend(handles=[Patch(color=colors[k], label=k) for k in colors if k in used],
              loc='lower right', fontsize=8)
    fig.tight_layout()
    fig.savefig(c.HERE / f'{name}_map.png', dpi=170)
    plt.close(fig)


def arc_region(rows, required_margin=5.):
    radii, angles = tuple(c.RADII_MM), tuple(c.AZIMUTHS)
    passed = np.array([[rows.get((r, t), {}).get('full_preview', False)
                        for t in angles] for r in radii])
    failed_r, failed_a = np.nonzero(~passed)
    failures = np.array(radii)[failed_r], np.radians(np.array(angles)[failed_a])
    best = None
    for i, r0 in enumerate(radii):
        for j, r1 in enumerate(radii[i+1:], i+1):
            for k, a0 in enumerate(angles):
                for end, a1 in enumerate(angles[k+1:], k+1):
                    if not passed[i:j+1, k:end+1].all():
                        break
                    area = .5*(r1*r1 - r0*r0)*math.radians(a1-a0)
                    if best is not None and best['area_mm2'] >= area:
                        continue
                    theta = np.clip(failures[1], math.radians(a0), math.radians(a1))
                    dot = np.cos(theta - failures[1])
                    nearest_r = np.clip(failures[0]*dot, r0, r1)
                    distances = np.sqrt(np.maximum(0., failures[0]**2 + nearest_r**2 -
                                                   2*failures[0]*nearest_r*dot))
                    margin = float(distances.min()) if distances.size else None
                    if margin is not None and margin + 1e-7 < required_margin:
                        continue
                    best = dict(radius_mm=[r0, r1], azimuth_deg=[a0, a1], area_mm2=area,
                                passing_grid_points=(j+1-i)*(end+1-k), failing_grid_margin_mm=margin)
    return best


def distance_to_region_mm(x, y, region):
    radius = 1000 * math.hypot(x, y)
    azimuth = math.degrees(math.atan2(y, x))
    nearest = np.clip(azimuth, *region['azimuth_deg'])
    cos_delta = math.cos(math.radians(azimuth - nearest))
    rho = np.clip(radius * cos_delta, *region['radius_mm'])
    return math.sqrt(max(0., radius**2 + rho**2 - 2*radius*rho*cos_delta))


def main():
    picks = {}
    raw = c.HERE / 'pick_raw.jsonl'
    if raw.exists():
        for line in raw.read_text().splitlines():
            row = json.loads(line)
            picks[row['radius_mm'], row['azimuth_deg']] = row
    places = place_rows()
    region = arc_region(picks)
    export('pick', picks)
    export('place', places)
    plot('pick', picks, region)
    plot('place', places)
    summary = dict(
        pickup_counts=Counter('pass' if row['full_preview'] else row['failure_stage'] for row in picks.values()),
        pick_grid_complete=len(picks) == len(places),
        pick_region=region,
        basket_grid_geometrically_blocked=len(places),
        existing_destination_table_separation_mm=1000*place_fixture(.135, .070),
        existing_destination_pick_region_distance_mm=(distance_to_region_mm(.135, .070, region)
                                                      if region else None))
    print(json.dumps(summary, indent=2))
    (c.HERE / 'sweep_summary.json').write_text(json.dumps(summary, indent=2) + '\n')


if __name__ == '__main__':
    main()
