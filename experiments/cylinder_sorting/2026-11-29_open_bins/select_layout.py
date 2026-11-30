"""Search rotated bin layouts on the same grid and verify both carry paths."""

import argparse
from collections import defaultdict
from itertools import combinations, product
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'scripts'))
import bin_geometry as bins
from sorting_layout import load, table_box
from sorting_sampler import SortingSampler


def grid():
    for radius, azimuth in product(range(100, 211, 5), range(15, 121, 5)):
        theta = math.radians(azimuth)
        yield radius, azimuth, radius*.001*math.cos(theta), radius*.001*math.sin(theta)


def disk_bound():
    """Necessary conditions at the grid centers for any square-bin yaw."""
    center, size, yaw = table_box(load())
    cosine, sine = math.cos(yaw), math.sin(yaw)
    sites = []
    for point in grid():
        dx, dy = point[2]-center[0], point[3]-center[1]
        coordinates = cosine*dx+sine*dy, -sine*dx+cosine*dy
        separation = math.hypot(*(max(0., abs(q)-width/2)
                                  for q, width in zip(coordinates, size[:2], strict=True)))
        if separation >= bins.OUTER/2+bins.GAP-1e-10:
            sites.append(point)
    links = defaultdict(set)
    for first, second in combinations(sites, 2):
        if math.dist(first[2:], second[2:]) >= bins.OUTER+bins.GAP-1e-10:
            links[first].add(second)
            links[second].add(first)
    pairs = sum(map(len, links.values()))//2
    triples = sum(len(links[a] & links[b]) for a in links for b in links[a])//6
    return dict(disk_bound_grid_centers=len(sites), disk_bound_pairs=pairs, disk_bound_triples=triples)


def rotated_candidates():
    table = bins.rectangle(*table_box(load()))
    opts = defaultdict(list)
    for point in grid():
        for angle in range(-45, 45, 5):
            poly = bins.footprint(point[2:], math.radians(angle))
            gap = bins.planar_gap(table, poly)
            if gap >= bins.GAP:
                opts[point].append((angle, poly, gap))
    candidates = []
    adjacency = defaultdict(set)
    for a, b in combinations(opts, 2):
        if math.dist(a[2:], b[2:]) < bins.OUTER+bins.GAP:
            continue
        for (yaw_a, poly_a, table_a), (yaw_b, poly_b, table_b) in product(opts[a], opts[b]):
            distance = bins.planar_gap(poly_a, poly_b)
            if distance >= bins.GAP:
                first, second = (a, yaw_a), (b, yaw_b)
                candidates.append((first, second, distance, min(table_a, table_b)))
                adjacency[first].add(second)
                adjacency[second].add(first)
    return candidates, adjacency


def check_layout(output):
    import drop_preview as drop

    candidates, adjacency = rotated_candidates()
    triangles = []
    for a, b, _, _ in candidates:
        triangles.extend((a, b, c) for c in adjacency[a] & adjacency[b] if b < c)
    shape = disk_bound() | {'pairs_with_table_clearance': len(candidates),
                            'triples_with_table_clearance': len(triangles)}
    drop.c.preview.rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = drop.c.PlanNode()
    try:
        preview = drop.Preview(node)
        cache = {}
        def arm_clearance(item):
            if item not in cache:
                center, yaw = item
                drop.c.memory_check()
                cache[item] = bins.saved_arm_clearance(drop.P, preview.model, preview.live,
                                                       preview.initial, center[2:], math.radians(yaw))
            return cache[item]

        geometry_groups = []
        for group in triangles:
            if min(map(arm_clearance, group)) >= .040:
                geometry_groups.append(group)
        valid_pairs = [(a,b,d,t) for a,b,d,t in candidates if min(arm_clearance(a), arm_clearance(b)) >= .040]
        valid_pairs.sort(key=lambda row: (min(row[2:]), min(arm_clearance(row[0]), arm_clearance(row[1]))),
                         reverse=True)
        shape.update(pairs_with_certified_arm_clearance=len(valid_pairs),
                     triples_with_certified_arm_clearance=len(geometry_groups))
        print(json.dumps(shape), flush=True)
        groups = geometry_groups + [pair[:2] for pair in valid_pairs]
        selected = []
        tried = []
        actual_pickcheck = None
        for group in groups:
            fixtures = tuple(bins.collision_object(f'preview_bin_{i}', site[2:], yaw=math.radians(yaw))
                             for i, (site, yaw) in enumerate(group))
            try:
                source = next(point for point in grid() if point[:2] == (155, 65))
                source_plan = preview.pickup(*source[2:], extra_objects=fixtures)
            except drop.c.Rejected as error:
                tried.append({'group': group, 'source_rejected': str(error)})
                continue
            rows = []
            for site, yaw in group:
                row, _ = preview.evaluate(site, source_plan, fixtures, math.radians(yaw))
                rows.append(row)
                if not row['full_preview']:
                    break
            tried.append({'group': group, 'previews': rows})
            if len(rows) != len(group) or not all(row['full_preview'] for row in rows):
                continue
            sampler = SortingSampler({})
            sample = sampler.draw()
            # Red receives the first site that also passes from the seeded
            # pickup pose used by the first live cycle.
            try:
                first_pick = preview.pickup(sample.x, sample.y, extra_objects=fixtures)
            except drop.c.Rejected as error:
                actual_pickcheck = str(error)
                selected = rows
                break
            for index, (site, yaw) in enumerate(group):
                actual_row, _ = preview.evaluate(site, first_pick, fixtures, math.radians(yaw))
                if actual_row['full_preview']:
                    others = [r for j, r in enumerate(rows) if j != index]
                    selected = [rows[index], *others]
                    actual_pickcheck = actual_row
                    break
            if not selected:
                selected = rows
                actual_pickcheck = 'No configured bin passed from the first seeded pickup.'
            break
        preview.verify_live()
        record = shape | {'selected': selected, 'validated_groups': tried, 'first_sample_drop': actual_pickcheck}
        output.write_text(json.dumps(record, indent=2, allow_nan=False) + '\n')
        print(json.dumps({'selected': selected, 'first_sample_drop': actual_pickcheck}, indent=2), flush=True)
    finally:
        node.destroy_node()
        drop.c.preview.rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.output is None:
        options, graph = rotated_candidates()
        print(json.dumps(disk_bound()))
        print('Table-only rotated pairs:', len(options))
        print('Table-only rotated triangles:', sum(len(graph[a] & graph[b]) for a,b,_,_ in options)//3)
    else:
        check_layout(args.output)
