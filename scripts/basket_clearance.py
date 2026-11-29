"""Euclidean clearance between a basket block and the modeled saved arm."""

from copy import deepcopy
import itertools
import math

import numpy as np
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive

from sorting_layout import BLOCK_SIZE


def rounded_block(block, margin):
    """The block swept by a sphere of radius margin, as a union of primitives."""
    obj = deepcopy(block)
    obj.primitives = []
    obj.primitive_poses = []
    dims = np.array(BLOCK_SIZE)
    half = dims / 2
    def add(kind, sizes, offset, long_axis=None):
        primitive = SolidPrimitive(type=kind, dimensions=list(sizes))
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = offset
        pose.orientation.w = 1.
        if long_axis == 0:
            pose.orientation.y = pose.orientation.w = math.sqrt(.5)
        elif long_axis == 1:
            pose.orientation.x = -math.sqrt(.5)
            pose.orientation.w = math.sqrt(.5)
        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose)
    for axis in range(3):
        size = dims.copy()
        size[axis] += 2 * margin
        add(SolidPrimitive.BOX, size, (0., 0., 0.))
        other = [i for i in range(3) if i != axis]
        for signs in itertools.product((-1, 1), repeat=2):
            offset = np.zeros(3)
            offset[other] = np.array(signs) * half[other]
            add(SolidPrimitive.CYLINDER, (dims[axis], margin), offset, axis)
    for signs in itertools.product((-1, 1), repeat=3):
        add(SolidPrimitive.SPHERE, (margin,), np.array(signs)*half)
    return obj


def arm_clearance(pick, model, live, block, state):
    isolated = deepcopy(live)
    isolated.world.collision_objects = [block]
    local = pick.local_scene(isolated, model)
    if not pick.clear(local, state):
        return 0.
    # MoveIt's Python distance can be unset for a world-only check. Find
    # an interval for Euclidean distance via exact rounded-box collision.
    low, high = 0., .32
    for _ in range(12):
        mid = (low + high) / 2
        local.apply_collision_object(rounded_block(block, mid))
        if pick.clear(local, state):
            low = mid
        else:
            high = mid
    return low


