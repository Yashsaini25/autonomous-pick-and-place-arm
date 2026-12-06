"""Shared open-bin geometry for Gazebo and private/live MoveIt scenes."""

from copy import deepcopy
import itertools
import math
from pathlib import Path
from xml.etree import ElementTree as ET

OUTER = .070
WALL = .005
RIM = .040
FLOOR = .026
GAP = .015
INNER = OUTER - 2 * WALL
CYLINDER_SDF = Path(__file__).resolve().parent.parent / '2026-11-27_plan_only/sorting_cylinder.sdf'
PALETTE = {'red': '0.85 0.10 0.10 1', 'green': '0.10 0.80 0.10 1', 'blue': '0.10 0.30 0.90 1'}


def parts(floor=FLOOR):
    """Return named boxes relative to a bin origin at world z = 0."""
    if not .025 <= floor < RIM:
        raise ValueError('Set the bin floor between 25 mm and the 40 mm rim.')
    wall_z = (RIM + floor) / 2
    edge = (OUTER - WALL) / 2
    height = RIM - floor
    return (
        ('floor', (OUTER, OUTER, floor), (0., 0., floor / 2)),
        ('east_wall', (WALL, OUTER, height), (edge, 0., wall_z)),
        ('west_wall', (WALL, OUTER, height), (-edge, 0., wall_z)),
        ('north_wall', (INNER, WALL, height), (0., edge, wall_z)),
        ('south_wall', (INNER, WALL, height), (0., -edge, wall_z)),
    )


def sdf(name, xy, color, floor=FLOOR, yaw=0.):
    surface = ET.parse(CYLINDER_SDF).find('model/link/collision/surface')
    root = ET.Element('sdf', version='1.9')
    model = ET.SubElement(root, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{xy[0]} {xy[1]} 0 0 0 {yaw}'
    link = ET.SubElement(model, 'link', name='bin')
    for part, size, xyz in parts(floor):
        for kind in ('collision', 'visual'):
            item = ET.SubElement(link, kind, name=f'{part}_{kind}')
            ET.SubElement(item, 'pose').text = ' '.join(map(str, (*xyz, 0, 0, 0)))
            box = ET.SubElement(ET.SubElement(item, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = ' '.join(map(str, size))
            if kind == 'collision':
                item.append(deepcopy(surface))
            else:
                material = ET.SubElement(item, 'material')
                for tag in ('ambient', 'diffuse'):
                    ET.SubElement(material, tag).text = PALETTE[color]
    return ET.tostring(root, encoding='unicode')


def rectangle(xy, sizes, yaw=0.):
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return tuple((xy[0] + cosine*x - sine*y, xy[1] + sine*x + cosine*y)
                 for x, y in ((-sizes[0]/2, -sizes[1]/2), (sizes[0]/2, -sizes[1]/2),
                              (sizes[0]/2, sizes[1]/2), (-sizes[0]/2, sizes[1]/2)))


def edges(polygon):
    return tuple(zip(polygon, polygon[1:] + polygon[:1], strict=True))


def planar_gap(first, second):
    """Euclidean planar clearance, or a negative separating-axis overlap."""
    separations = []
    for (ax, ay), (bx, by) in (*edges(first), *edges(second)):
        length = math.hypot(bx-ax, by-ay)
        nx, ny = (ay-by)/length, (bx-ax)/length
        a = [x*nx + y*ny for x, y in first]
        b = [x*nx + y*ny for x, y in second]
        separations.append(max(min(a)-max(b), min(b)-max(a)))
    if max(separations) <= 0.:
        return max(separations)

    def edge_distance(point, start, end):
        dx, dy = end[0]-start[0], end[1]-start[1]
        u = ((point[0]-start[0])*dx + (point[1]-start[1])*dy)/(dx*dx + dy*dy)
        u = min(1., max(0., u))
        return math.hypot(point[0]-start[0]-u*dx, point[1]-start[1]-u*dy)

    return min(edge_distance(p, a, b)
               for x, y in ((first, second), (second, first))
               for p in x for a, b in edges(y))


def footprint(xy, yaw=0.):
    return rectangle(xy, (OUTER, OUTER), yaw)


def collision_object(name, xy, floor=FLOOR, yaw=0.):
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive

    obj = CollisionObject(id=name, operation=CollisionObject.ADD)
    obj.header.frame_id = 'world'
    obj.pose.position.x, obj.pose.position.y = xy
    obj.pose.orientation.z = math.sin(yaw/2)
    obj.pose.orientation.w = math.cos(yaw/2)
    for _, size, xyz in parts(floor):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.w = 1.
        obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size)))
        obj.primitive_poses.append(pose)
    return obj


def saved_arm_clearance(pick, model, scene, state, xy, yaw=0., *, size=None):
    """Conservative Euclidean distance from the saved arm to the bin."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive

    envelope = collision_object('sorting_bin_envelope', xy)
    envelope.pose.position.z = RIM / 2
    envelope.pose.orientation.z = math.sin(yaw/2)
    envelope.pose.orientation.w = math.cos(yaw/2)
    measures = (OUTER, OUTER, RIM) if size is None else size
    half = tuple(size/2 for size in measures)

    def geometry(radius):
        envelope.primitives = []
        envelope.primitive_poses = []

        def add(kind, dimensions, xyz, axis=2):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = xyz
            pose.orientation.w = 1.
            if axis == 0:
                pose.orientation.y = pose.orientation.w = math.sqrt(.5)
            elif axis == 1:
                pose.orientation.x = -math.sqrt(.5)
                pose.orientation.w = math.sqrt(.5)
            envelope.primitives.append(SolidPrimitive(type=kind, dimensions=dimensions))
            envelope.primitive_poses.append(pose)

        if radius == 0.:
            add(SolidPrimitive.BOX, list(measures), (0., 0., 0.))
            return
        for axis in range(3):
            size = list(measures)
            size[axis] += 2*radius
            add(SolidPrimitive.BOX, size, (0., 0., 0.))
            other = [i for i in range(3) if i != axis]
            for signs in itertools.product((-1, 1), repeat=2):
                xyz = [0., 0., 0.]
                for i, sign in zip(other, signs, strict=True):
                    xyz[i] = sign*half[i]
                add(SolidPrimitive.CYLINDER, [measures[axis], radius], xyz, axis)
        for signs in itertools.product((-1, 1), repeat=3):
            add(SolidPrimitive.SPHERE, [radius],
                tuple(sign*size for sign, size in zip(signs, half, strict=True)))

    geometry(0.)
    world = deepcopy(scene)
    world.world.collision_objects = [envelope]
    local = pick.local_scene(world, model)
    try:
        if not pick.clear(local, state):
            return 0.
        # Rounded clearance of the outer envelope is a lower bound for
        # the open geometry. Find it from below to within 0.079 mm.
        low, high = 0., .32
        for _ in range(12):
            mid = (low + high) / 2
            geometry(mid)
            local.apply_collision_object(envelope)
            if pick.clear(local, state):
                low = mid
            else:
                high = mid
        return low
    finally:
        # The Python MoveIt binding can retain this temporary object's
        # collision geometry across local PlanningScene instances.
        local.apply_collision_object(CollisionObject(id=envelope.id, operation=CollisionObject.REMOVE))
