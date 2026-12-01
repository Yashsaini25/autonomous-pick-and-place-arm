"""Measure joint 1 limit margins in private pickup and release previews."""
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'experiments/cylinder_sorting/2026-11-29_open_bins'),
                str(ROOT / 'experiments/cylinder_sorting/2026-11-27_plan_only'),
                str(ROOT / 'scripts')]
import bin_geometry as bins
import cylinder_preview as c
import drop_preview as drop
from sorting_layout import load
from sorting_sampler import SortingSampler
import rclpy

OUT = Path(__file__).with_name('joint1_margins.json')
LOW, HIGH = -1.5708, 1.5708

def measure(q):
    angle = float(q[0])
    return {'angle_deg': math.degrees(angle), 'margin_deg': math.degrees(min(angle-LOW, HIGH-angle))}

def record_path(path):
    points = [measure(p.positions) for p in path.points]
    return {'start': points[0], 'end': points[-1], 'minimum_margin': min(points, key=lambda x:x['margin_deg'])}

def main():
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = c.PlanNode()
    report = {'limits_rad': [LOW, HIGH], 'sites': [], 'pick_region': []}
    try:
        preview = drop.Preview(node)
        conf = load()
        fixtures = tuple(bins.collision_object('preview_'+color, conf['baskets'][color])
                         for color in ('red','green','blue'))
        sample = SortingSampler(conf['baskets']).draw()
        pickup = preview.pickup(sample.x, sample.y, extra_objects=fixtures)
        ik, carry, state, result, balance = pickup
        for color in ('red','green','blue'):
            x,y = conf['baskets'][color]
            row, data = preview.evaluate((0, 0, x, y), pickup, fixtures, 0.)
            if not data:
                raise RuntimeError(f'{color} private release rejected: {row.get("reason")}')
            path, end = data
            item = {'color':color, 'pick': measure(result['descent'].points[-1].positions),
                    'lift_to_carry': record_path(result['lifts'][-1]),
                    'carry_to_release': record_path(path), 'release': measure(end)}
            report['sites'].append(item)
            OUT.write_text(json.dumps(report, indent=2)+'\n')
            print(json.dumps(item), flush=True)
            if min(item['pick']['margin_deg'], item['lift_to_carry']['minimum_margin']['margin_deg'],
                   item['carry_to_release']['minimum_margin']['margin_deg'], item['release']['margin_deg']) < 1.:
                raise RuntimeError(f'{color} reaches within 1 degree of the joint 1 limit')
        for radius, azimuth, x, y in c.points():
            if not (140 <= radius <= 155 and 50 <= azimuth <= 120):
                continue
            c.memory_check()
            ik, carry, state, result, balance = preview.pickup(x, y, extra_objects=fixtures)
            item = {'radius_mm':radius,'azimuth_deg':azimuth,
                    'pick':measure(result['descent'].points[-1].positions),
                    'descent':record_path(result['descent']),
                    'carry':measure(carry), 'lift':record_path(result['lifts'][-1])}
            report['pick_region'].append(item)
            OUT.write_text(json.dumps(report, indent=2)+'\n')
            print('pickup',radius,azimuth,'joint1',item['pick']['angle_deg'],'margin',item['pick']['margin_deg'], flush=True)
            if min(item['descent']['minimum_margin']['margin_deg'],item['lift']['minimum_margin']['margin_deg']) < 1.:
                raise RuntimeError(f'Pickup {radius} mm {azimuth} degrees reaches within 1 degree of joint 1 limit')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
