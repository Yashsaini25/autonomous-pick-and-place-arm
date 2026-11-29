"""Shared dimensions and identifiers for the private and live sorting layouts."""

import math
from pathlib import Path

import yaml

from sorting_sampler import AZIMUTH_DEG, COLORS, RADII_M

ROOT = Path(__file__).resolve().parents[1]
CONFIG = Path(__file__).with_name('cylinder_layout.yaml')
BLOCK_SIZE = (.060, .060, .040)
CYLINDER_ID = 'sorting_cylinder'
TABLE_ID = 'sorting_pick_table'
OLD_CUBE = 'pick_cube_01'
OLD_PICK = 'pick_cube_support_01'
OLD_DEST = 'place_cube_support_01'


def load(path=CONFIG):
    obj = yaml.safe_load(Path(path).read_text())
    if tuple(obj['baskets']) != COLORS:
        raise ValueError('List red, green and blue in the basket configuration')
    return obj


def table_box(conf):
    table = conf['table']
    if table['shape'] != 'rotated_box' or table['id'] != TABLE_ID:
        raise ValueError('Use the verified rotated-box table named sorting_pick_table.')
    yaw = math.radians(table['yaw_deg'])
    middle = math.radians(sum(AZIMUTH_DEG) / 2)
    if not math.isclose(yaw, middle):
        raise ValueError('Set table yaw to the bisector of the tested arc')
    half = math.radians((AZIMUTH_DEG[1] - AZIMUTH_DEG[0]) / 2)
    lo, hi = RADII_M
    margin = table['margin_m']
    if (not math.isfinite(margin) or margin < 0 or table['thickness_m'] <= 0 or
            not math.isclose(table['center_z_m'] + table['thickness_m']/2, .040, abs_tol=1e-9)):
        raise ValueError('The table needs a finite margin and its top must be at z = 0.040 m.')
    leading, trailing = lo * math.cos(half) - margin, hi + margin
    mid = (leading + trailing) / 2
    xyz = (mid * math.cos(yaw), mid * math.sin(yaw), table['center_z_m'])
    size = (trailing - leading, 2 * (hi * math.sin(half) + margin), table['thickness_m'])
    return xyz, size, yaw


def arc_distance(x, y):
    radius = math.hypot(x, y)
    angle = math.atan2(y, x)
    lo, hi = map(math.radians, AZIMUTH_DEG)
    near = min(hi, max(lo, angle))
    cosine = math.cos(angle - near)
    projected = min(RADII_M[1], max(RADII_M[0], radius * cosine))
    return math.sqrt(max(0., radius**2 + projected**2 - 2 * radius * projected * cosine))


def table_block_gap(conf, x, y):
    """Signed separating-axis gap for the centered, axis-aligned basket block."""
    center, size, yaw = table_box(conf)
    c, s = math.cos(yaw), math.sin(yaw)
    delta = (x - center[0], y - center[1])
    table_axes = ((c, s), (-s, c))
    half = BLOCK_SIZE[0] / 2
    gaps = [-min(size[2], BLOCK_SIZE[2])]
    for nx, ny in ((1., 0.), (0., 1.), *table_axes):
        r_table = sum(d/2 * abs(nx*a + ny*b)
                      for d, (a, b) in zip(size[:2], table_axes, strict=True))
        r_block = half * (abs(nx) + abs(ny))
        gaps.append(abs(nx*delta[0] + ny*delta[1]) - r_table - r_block)
    return max(gaps)


def table_intersects_block(conf, x, y):
    return table_block_gap(conf, x, y) < 0.


def basket_pair_valid(first, second):
    return (math.dist(first, second) >= .070 - 1e-10 and
            any(abs(first[axis] - second[axis]) >= BLOCK_SIZE[axis] - 1e-10
                for axis in (0, 1)))
