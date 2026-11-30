"""Private extended-grid triple and pickup moment analysis."""
import csv
import itertools
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
OLD = ROOT / 'experiments/cylinder_sorting/2026-11-29_open_bins'
EXT = ROOT / 'experiments/cylinder_sorting/2026-11-30_batch4_extended'
sys.path[:0] = [str(OLD), str(EXT), str(ROOT / 'experiments/cylinder_sorting/2026-11-27_plan_only'), str(ROOT / 'scripts')]
import bin_geometry as bins
import cylinder_preview as c
import drop_preview as drop
import gravity_moments as gravity
from sorting_sampler import SortingSampler
import rclpy

HERE = Path(__file__).resolve().parent

def main():
    rows = {(int(r['radius_mm']), int(r['azimuth_deg'])): r for r in
            csv.DictReader((EXT / 'drop_map_extended.csv').open())}
    data = json.loads((EXT / 'gravity_moments.json').read_text())['candidates']
    candidates = [r for r in data if abs(r['release_joints_rad'][0]) <= 1.5708
                  and float(rows[(r['radius_mm'], r['azimuth_deg'])]['bin_table_gap_mm']) >= 15
                  and float(rows[(r['radius_mm'], r['azimuth_deg'])]['saved_start_arm_clearance_lower_bound_mm']) >= 40]
    candidates.sort(key=lambda r: abs(r['total_joint2_moment_nm']))
    def gap(a, b):
        return bins.planar_gap(bins.footprint((a['x_m'], a['y_m'])),
                               bins.footprint((b['x_m'], b['y_m']))) >= .015
    links = {i: set() for i in range(len(candidates))}
    for i, j in itertools.combinations(range(len(candidates)), 2):
        if gap(candidates[i], candidates[j]):
            links[i].add(j)
            links[j].add(i)
    groups = [(candidates[i], candidates[j], candidates[k])
              for i in links for j in links[i] if i < j
              for k in links[i] & links[j] if j < k]
    groups.sort(key=lambda g: max(abs(x['total_joint2_moment_nm']) for x in g))
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = c.PlanNode()
    try:
        preview = drop.Preview(node)
        model = gravity.GravityModel()
        mass = float(c.ET.parse(c.SWEEP_ROOT / '2026-11-24_scene_restore/pick_cube_01.sdf').findtext('model/link/inertial/mass'))
        pick_results = []
        for radius, azimuth, x, y in c.points():
            if not (140 <= radius <= 155 and 50 <= azimuth <= 120):
                continue
            c.memory_check()
            try:
                ik, carry, state, result, balance = preview.pickup(x, y)
                positions = drop.P.joint_values(state)
                stages = {}
                for stage, q in [('descent', result['descent'].points[-1].positions), ('carry', carry)]:
                    q = list(q)
                    values = dict(positions)
                    values.update(dict(zip(drop.P.ARM, q, strict=True)))
                    center = (x, y, .05) if stage == 'descent' else ik.fk(q)[0]
                    arm, payload, _ = model.moments(values, center if stage == 'carry' else None, mass)
                    stages[stage] = {name: arm[name]+payload[name] for name in arm}
                pick_results.append({'radius_mm': radius, 'azimuth_deg': azimuth, 'stages': stages})
                print('pickup', radius, azimuth, 'pass', flush=True)
            except c.Rejected as error:
                pick_results.append({'radius_mm': radius, 'azimuth_deg': azimuth, 'error': str(error)})
                print('pickup', radius, azimuth, 'rejected', str(error), flush=True)
            (HERE / 'pickup_moments.json').write_text(json.dumps(pick_results, indent=2)+'\n')
        if any('error' in r for r in pick_results):
            raise RuntimeError('At least one pickup region point failed its private preview; inspect pickup_moments.json.')
        for group in groups:
            fixtures = tuple(bins.collision_object(f'preview_bin_{i}', (r['x_m'], r['y_m'])) for i,r in enumerate(group))
            try:
                source = next(p for p in c.points() if p[:2] == (155, 65))
                pickup = preview.pickup(*source[2:], extra_objects=fixtures)
                output = []
                for r in group:
                    point = (r['radius_mm'], r['azimuth_deg'], r['x_m'], r['y_m'])
                    row, _ = preview.evaluate(point, pickup, fixtures, 0.)
                    output.append(row)
                    if not row['full_preview']:
                        break
                if len(output) != 3 or not all(r['full_preview'] for r in output):
                    continue
                sample = SortingSampler({}).draw()
                seeded = preview.pickup(sample.x, sample.y, extra_objects=fixtures)
                first = []
                for r in group:
                    row, _ = preview.evaluate((r['radius_mm'], r['azimuth_deg'], r['x_m'], r['y_m']), seeded, fixtures, 0.)
                    first.append(row)
                if not any(r['full_preview'] for r in first):
                    continue
                selected = {'sites': group, 'combined_previews': output, 'seeded_previews': first,
                            'candidate_count': len(candidates), 'triple_count': len(groups)}
                (HERE / 'selection.json').write_text(json.dumps(selected, indent=2, allow_nan=False)+'\n')
                print('SELECTED', [(r['radius_mm'],r['azimuth_deg']) for r in group], flush=True)
                break
            except c.Rejected as error:
                print('layout rejected', str(error), flush=True)
        else:
            raise RuntimeError('No full triple passed combined validation.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
