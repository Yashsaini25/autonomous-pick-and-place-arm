"""Read-only saved-start clearance check for selected extended-grid sites."""

import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OLD = ROOT / 'experiments/cylinder_sorting/2026-11-29_open_bins'
sys.path[:0] = [str(OLD), str(ROOT / 'experiments/cylinder_sorting/2026-11-27_plan_only'),
                str(ROOT / 'scripts')]
import bin_geometry as bins
import cylinder_preview as cylinder
import drop_preview
from sorting_layout import load, table_box

SITES = ((140, 10), (145, 155), (145, 0), (155, 160),
         (140, 15), (140, 5), (145, 5), (145, 10), (140, 0),
         (150, 0), (160, 155), (190, 30))
YAW = math.radians(-10.)
PAIR_CHECKS = (((140, 10), (145, 155)), ((140, 15), (145, 155)),
               ((140, 5), (145, 155)), ((145, 5), (145, 155)),
               ((145, 10), (145, 155)), ((140, 0), (145, 155)),
               ((145, 0), (145, 155)))


def main():
    import rclpy
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = cylinder.PlanNode()
    try:
        preview = drop_preview.Preview(node)
        rows = {(int(row['radius_mm']), int(row['azimuth_deg'])): row
                for row in __import__('csv').DictReader(
                    (HERE / 'drop_map_extended.csv').open(newline=''))}
        table = bins.rectangle(*table_box(load()))
        result = []
        for site in SITES:
            row = rows[site]
            xy = (float(row['x_m']), float(row['y_m']))
            outline = bins.footprint(xy, YAW)
            result.append({
                'site_radius_mm_azimuth_deg': list(site),
                'full_preview': row['full_preview'],
                'table_gap_mm_yaw_minus_10': 1000*bins.planar_gap(outline, table),
                'saved_start_arm_clearance_mm_yaw_minus_10': 1000*bins.saved_arm_clearance(
                    drop_preview.P, preview.model, preview.live, preview.initial, xy, YAW),
            })
        pair_gaps = []
        for first, second in PAIR_CHECKS:
            ra, rb = rows[first], rows[second]
            outlines = [bins.footprint((float(r['x_m']), float(r['y_m'])), YAW)
                        for r in (ra, rb)]
            pair_gaps.append({'sites': [list(first), list(second)],
                              'bin_gap_mm': 1000*bins.planar_gap(*outlines)})
        triple = [rows[(150, 0)], rows[(160, 155)], rows[(190, 30)]]
        outlines = [bins.footprint((float(r['x_m']), float(r['y_m'])), YAW) for r in triple]
        triple_gaps = [1000*bins.planar_gap(outlines[i], outlines[j])
                       for i in range(3) for j in range(i+1, 3)]
        print(json.dumps({'yaw_deg': -10., 'sites': result, 'pair_checks': pair_gaps,
                          'triple_sites': [[150, 0], [160, 155], [190, 30]],
                          'triple_pair_gaps_mm': triple_gaps}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
