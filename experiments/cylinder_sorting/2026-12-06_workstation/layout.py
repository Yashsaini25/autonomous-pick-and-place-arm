"""Shared Gazebo and MoveIt geometry for the integrated sorting workstation."""

from copy import deepcopy
from dataclasses import dataclass, replace
import json
import math
import re
from uuid import uuid4
from xml.etree import ElementTree as ET

from demo import pilot, w
from restore_cylinder_scene import Object, bins, sdf
from sorting_sampler import Sample

DECK_TOP = .008
PICK_TOP = .040
GRID = .010
SLOT_RELEASE = .003
SLOT_SETTLE = .007
PICK = Object(w.c.TABLE, (.010, .141, (DECK_TOP + PICK_TOP) / 2), 0.,
              (.200, .090, PICK_TOP - DECK_TOP))
DECK = Object('station_baseboard', (-.005, .050, DECK_TOP / 2), 0., (.430, .400, DECK_TOP))
# Base mesh starts at world z=50 mm, with a 121.25 mm square footprint.
# A 0.5 mm seam keeps the mounting pedestal out of the arm collider.
MOUNT = Object('station_arm_mount', (0., 0., (.0495 + DECK_TOP) / 2), 0.,
               (.128, .128, .0495 - DECK_TOP))
MARKERS = tuple((x, y) for x in (-.201, .191) for y in (-.131, .231))
# Preserve the proven first-slot coordinates. Test the extended end separately.
SLOT_DELTAS = {'red': (-.038, 0.), 'green': (0., -.038), 'blue': (0., .038)}
PICKUPS = (
    ('17B-14', 'green', .03804177348752879, .13541381625172516),
    ('17B-16', 'red', .012480933334352618, .1532682945403804),
    ('17B-13', 'blue', -.038814502101456, .14407419170641547),
    ('19-9', 'red', .087847347804802675, .12506618050937063),
    ('19-17', 'blue', -.07215190756018494, .13299501186564683),
)


@dataclass(frozen=True)
class Slot:
    tray: Object
    index: int
    xy: tuple

    @property
    def key(self):
        return f'{self.tray.color.upper()}-{self.index}'

    @property
    def destination(self):
        # The legacy controller's release and settling tests use a slot-centred
        # target. Both simulators still use the full tray collider.
        return replace(self.tray, xyz=(*self.xy, 0.))


def build(count, *, cylinder_names=None):
    config = w.load()
    fixtures = [DECK, MOUNT, PICK]
    slots = {}
    for color, delta in SLOT_DELTAS.items():
        first = tuple(config['baskets'][color])
        second = tuple(a + b for a, b in zip(first, delta, strict=True))
        center = tuple((a + b) / 2 for a, b in zip(first, second, strict=True))
        sizes = tuple(.058 + abs(d) for d in delta)
        tray = Object(f'sorting_bin_{color}', (*center, 0.), 0.,
                      (*sizes, bins.RIM), color=color, floor_z_m=bins.FLOOR)
        fixtures.append(tray)
        slots[color] = tuple(Slot(tray, i, xy) for i, xy in enumerate((first, second), 1))
    samples, objects = [], []
    if cylinder_names is not None and len(cylinder_names) != count:
        raise ValueError('The initial layout has the wrong number of cylinder IDs')
    for index, (source, color, x, y) in enumerate(PICKUPS[:count]):
        sample = Sample(x, y, .050, color, slots[color][0].xy)
        samples.append(sample)
        prefix = f'sorting_cylinder_station_{source.lower().replace("-", "_")}_'
        name = prefix + uuid4().hex if cylinder_names is None else cylinder_names[index]
        if not re.fullmatch(re.escape(prefix) + '[0-9a-f]{32}', name):
            raise ValueError(f'Unexpected initial cylinder ID for {source}: {name}')
        objects.append(pilot.mk_spec(sample, name))
    return config, fixtures + objects, samples, slots


def scene_layout(specs, slots):
    return dict(objects=[vars(item) for item in specs],
                slots={color: [dict(key=slot.key, xy=list(slot.xy)) for slot in values]
                       for color, values in slots.items()},
                reference_markers_m=MARKERS)


def load_initial_scene(path):
    saved = json.loads(path.read_text())
    names = [item['name'] for item in saved['objects'] if item['cylinder']]
    config, specs, samples, slots = build(3, cylinder_names=names)
    if saved != json.loads(json.dumps(scene_layout(specs, slots))):
        raise ValueError('The initial-world scene differs from the approved workstation layout')
    return config, specs, samples, slots


def validate(specs, slots):
    fixtures = [item for item in specs if not item.cylinder and item != DECK]
    objects = [item for item in specs if item.cylinder]
    outlines = {item.name: bins.rectangle(item.xyz, item.sizes) for item in fixtures}

    def board_edge(xy):
        return min(size / 2 - abs(a - b)
                   for a, b, size in zip(xy[:2], DECK.xyz[:2], DECK.sizes[:2], strict=True))

    for i, item in enumerate(fixtures):
        outline = outlines[item.name]
        w.require(min(map(board_edge, outline)) >= .010, f'Insufficient deck margin for {item.name}')
        for other in fixtures[:i]:
            w.require(bins.planar_gap(outline, outlines[other.name]) >= .005,
                      f'Fixture spacing below 5 mm for {item.name} and {other.name}')
    for i, item in enumerate(objects):
        w.require(all(abs(a - b) + item.sizes[1] + .001 <= size / 2
                      for a, b, size in zip(item.xyz[:2], PICK.xyz[:2], PICK.sizes[:2], strict=True)),
                  f'Footprint exceeds pickup platform for {item.name}')
        w.require(all(math.dist(item.xyz[:2], prior.xyz[:2]) >= .026 for prior in objects[:i]),
                  f'Pickup cylinders are too close to {item.name}')
    for first, second in slots.values():
        w.require(math.dist(first.xy, second.xy) - SLOT_RELEASE - SLOT_SETTLE >= .026,
                  f'Insufficient slot separation in {first.tray.name}')
        for slot in first, second:
            w.require(wall_clearance(slot.tray, slot.xy, math.sqrt(2)*.010 + SLOT_SETTLE) >= .002,
                      f'Insufficient drop envelope clearance in {slot.key}')
    w.require(all(board_edge(marker) >= .012 for marker in MARKERS), 'Reference marker exceeds deck')


def wall_clearance(tray, xy, radius):
    return min(size / 2 - bins.WALL - abs(a - b) - radius
               for a, b, size in zip(xy, tray.xyz[:2], tray.sizes[:2], strict=True))


def tray_parts(item):
    x, y, rim = item.sizes
    floor = item.floor_z_m
    wall = bins.WALL
    wall_z = (rim + floor) / 2
    depth = rim - floor
    yield 'floor', (x, y, floor-DECK_TOP), (0., 0., (floor+DECK_TOP)/2)
    for sign in (-1, 1):
        yield f'x_wall_{sign}', (wall, y, depth), (sign*(x-wall)/2, 0., wall_z)
        yield f'y_wall_{sign}', (x-2*wall, wall, depth), (0., sign*(y-wall)/2, wall_z)


def tray_collision(item):
    obj = w.c.shape(item.name, item.xyz, w.c.SolidPrimitive.BOX, item.sizes, 0.)
    obj.primitives.clear()
    obj.primitive_poses.clear()
    for _, size, xyz in tray_parts(item):
        obj.primitives.append(w.c.SolidPrimitive(type=w.c.SolidPrimitive.BOX, dimensions=list(size)))
        obj.primitive_poses.append(w.c.pose(*xyz))
    return obj


def box(link, name, size, xyz, color=None):
    kind = 'visual' if color else 'collision'
    item = ET.SubElement(link, kind, name=name)
    ET.SubElement(item, 'pose').text = ' '.join(map(str, (*xyz, 0., 0., 0.)))
    ET.SubElement(ET.SubElement(ET.SubElement(item, 'geometry'), 'box'), 'size').text = (
        ' '.join(map(str, size)))
    if color:
        material = ET.SubElement(item, 'material')
        for tag in ('ambient', 'diffuse'):
            ET.SubElement(material, tag).text = color
    return item


INK = '0.92 0.96 0.99 1'
DARK = '0.025 0.035 0.050 1'
FONT = {
    '0': 'abcfed', '1': 'bc', '2': 'abged', '3': 'abgcd', '4': 'fgbc',
    '5': 'afgcd', '6': 'afgecd', '7': 'abc', '8': 'abcdefg', '9': 'abfgcd',
    '-': 'g', 'X': 'fegbc', 'Y': 'fbgc', 'A': 'abcefg', 'B': 'fegcd',
    'M': 'abcef', '+': 'gi',
}
SEGMENTS = {
    'a': (0, 2, 3, .5), 'g': (0, 0, 3, .5), 'd': (0, -2, 3, .5),
    'f': (-1.5, 1, .5, 1.65), 'b': (1.5, 1, .5, 1.65),
    'e': (-1.5, -1, .5, 1.65), 'c': (1.5, -1, .5, 1.65), 'i': (0, 0, .5, 2.2),
}


def label(link, name, text, x, y, z, scale=1., color=INK):
    for i, char in enumerate(text):
        for segment in FONT.get(char, ''):
            dx, dy, sx, sy = SEGMENTS[segment]
            box(link, f'{name}_{i}_{segment}', (sx*scale*.001, sy*scale*.001, .00012),
                (x + ((i - (len(text)-1)/2)*4.7+dx)*scale*.001, y+dy*scale*.001, z), color)


def make_sdf(item, slots):
    if item.cylinder:
        return sdf(item)
    root = ET.Element('sdf', version='1.9')
    model = ET.SubElement(root, 'model', name=item.name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = ' '.join(map(str, (*item.xyz, 0., 0., 0.)))
    link = ET.SubElement(model, 'link', name='body')
    if item.floor_z_m is not None:
        surface = ET.parse(bins.CYLINDER_SDF).find('model/link/collision/surface')
        for name, size, xyz in tray_parts(item):
            box(link, name, size, xyz).append(deepcopy(surface))
            box(link, name, size, xyz, bins.PALETTE[item.color])
        for slot in slots[item.color]:
            x, y = (a-b for a,b in zip(slot.xy, item.xyz[:2], strict=True))
            z = item.floor_z_m + .00015
            for axis in (0, 1):
                for sign in (-1, 1):
                    offset = [x, y]
                    offset[axis] += sign*.012
                    size = [.026, .026]
                    size[axis] = .00075
                    box(link, f'slot{slot.index}_{axis}_{sign}', (*size, .00012), (*offset, z), INK)
            label(link, f'slot_label_{slot.index}', str(slot.index), x, y-.019, z)
    else:
        box(link, 'solid', item.sizes, (0., 0., 0.))
        color = {DECK.name: '.28 .32 .38 1', PICK.name: '.13 .20 .27 1',
                 MOUNT.name: '.44 .49 .56 1'}[item.name]
        box(link, 'finish', item.sizes, (0., 0., 0.), color)
        top = item.sizes[2]/2 + .00012
        if item == PICK:
            for axis, limits in enumerate(((-8, 10), (10, 18))):
                for cell in range(*limits):
                    xy = [0., 0.]
                    xy[axis] = cell*GRID - item.xyz[axis]
                    size = [a - .012 for a in item.sizes[:2]]
                    size[axis] = .00065
                    box(link, f'grid_{axis}_{cell}', (*size, .00012), (*xy, top),
                        INK if cell in (0, 14) else '.40 .51 .63 1')
                    if cell % 2 == 0:
                        xy[1-axis] = (-1 if axis == 0 else 1)*(item.sizes[1-axis]/2-.0035)
                        label(link, f'grid_label_{axis}_{cell}', str(cell*10), *xy, top, .59)
            for i, (_, _, x, y) in enumerate(PICKUPS, 1):
                x, y = x-item.xyz[0], y-item.xyz[1]
                for axis in (0, 1):
                    for sign in (-1, 1):
                        offset = [x, y]
                        offset[axis] += sign*.012
                        size = [.006, .006]
                        size[axis] = .001
                        box(link, f'pickup_{i}_{axis}_{sign}', (*size, .00012),
                            (*offset, top+.00015), '.24 .92 .82 1')
        if item == DECK:
            for i, (x, y) in enumerate(MARKERS):
                x, y = x-item.xyz[0], y-item.xyz[1]
                box(link, f'marker_{i}_background', (.024, .024, .00012), (x, y, top), INK)
                pattern = (0x2d, 0x5a, 0x19, 0x67)[i]
                for row in range(5):
                    for col in range(5):
                        if row in (0, 4) or col in (0, 4) or pattern & (1 << ((row-1)*3+col-1)):
                            box(link, f'marker_{i}_{row}_{col}', (.004, .004, .00012),
                                (x+(col-2)*.004, y+(row-2)*.004, top+.00015), DARK)
            for i in range(-150, 151, 50):
                label(link, f'deck_x_{i}', str(i), i*.001-item.xyz[0], -.177, top, 1.2)
                box(link, f'deck_x_tick_{i}', (.0012, .007, .00012),
                    (i*.001-item.xyz[0], -.166, top), INK)
            label(link, 'x_axis', '+X', .178, -.167, top, 1.3)
            label(link, 'y_axis', '+Y', .178, .163, top, 1.3)
    return ET.tostring(root, encoding='unicode')
