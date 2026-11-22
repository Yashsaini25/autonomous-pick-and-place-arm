"""Enumerate the existing planner's headings for private cube-pose previews."""
import json
import math
import sys
from collections import defaultdict
from copy import deepcopy
from pathlib import Path

import numpy as np
import rclpy

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'src/robot_arm_control'))
from robot_arm_control import plan_measured_pick as p
from robot_arm_control.reset_pick_start import INITIAL, SUPPORT_XY

held = p.held
saved_candidates = p.grasp_candidates


def yaw_of(transform):
    return math.degrees(math.atan2(transform[1, 0], transform[0, 0]))


def set_yaw(pose, degrees):
    half = math.radians(degrees) / 2
    q = pose.orientation
    q.x = q.y = 0.
    q.z, q.w = math.sin(half), math.cos(half)


def face_distance(transform, half, axis):
    tangents = [i for i in range(3) if i != axis]
    extent = np.asarray(held.CUBE_SIZE) / 2
    u, v = extent[tangents]
    polygon = np.array([[-u, -v], [u, -v], [u, v], [-u, v]])
    face = extent[axis] * np.sign(transform[axis, 3])
    for i in range(3):
        normal = transform[:3, i]
        for sign in (-1, 1):
            distance = sign * (polygon @ normal[tangents] + face * normal[axis]
                               - transform[:3, 3] @ normal) - half[i]
            clipped = []
            for j, a in enumerate(polygon):
                k = (j + 1) % len(polygon)
                d, e = distance[j], distance[k]
                if d <= 0:
                    clipped.append(a)
                if (d <= 0) != (e <= 0):
                    clipped.append(a + d / (d - e) * (polygon[k] - a))
            if len(clipped) < 3:
                return 0.
            polygon = np.array(clipped)
    following = np.roll(polygon, -1, axis=0)
    cross = polygon[:, 0] * following[:, 1] - following[:, 0] * polygon[:, 1]
    if abs(sum(cross)) < 1e-12:
        return 0.
    center = (cross[:, None] * (polygon + following)).sum(axis=0) / (3 * sum(cross))
    return float(1000 * min(extent[tangents] - abs(center)))


def metrics(kin, base, plan, cube, jaw):
    arm = plan['stages']['descent'].points[-1].positions
    state = p.state_at(base, arm, jaw(plan['gripper_contact_opening']))
    frames = kin.transforms(p.joint_values(state))
    axis = 'XY'.index(plan['grasp_face'][-1])
    result = dict(face=plan['grasp_face'], heading=plan['grasp_yaw_adjustment_deg'],
                  jaw_axis_yaw=yaw_of(frames[held.TOOL_LINK]))
    for i in (1, 2):
        name = f'finger_{i}'
        box = kin.model.find(f"link[@name='{name}']/collision")
        relative = np.linalg.solve(cube, frames[name] @ p.origin(box.find('origin')))
        half = p.vector(box.find('geometry/box').get('size')) / 2
        result[f'pad_angle_f{i}'] = math.degrees(math.acos(np.clip(abs(relative[axis, 0]), 0, 1)))
        result[f'edge_dist_f{i}_mm'] = face_distance(relative, half, axis)
    return result


def candidates(node, scene, measured, seed, jaw):
    _, kin = held.load_models(node.call, scene.robot_state)
    kin.high[1] = min(kin.high[1], math.radians(41.96))
    cube = p.pose_transform(measured[held.CUBE_ID])
    joints = p.joint_values(scene.robot_state)
    current = np.array([joints[name] for name in p.ARM])
    groups = defaultdict(list)
    for candidate in saved_candidates(kin, cube[:3, 3], cube, seed, current):
        groups[candidate[:2]].append(candidate)
    for key, group in groups.items():
        p.grasp_candidates = lambda *args: iter(group)
        try:
            try:
                plan = p.plan_pick(node, scene, measured, seed, jaw)
            except RuntimeError as error:
                if not str(error).startswith('No valid measured-pose pick found.'):
                    raise
                yield dict(face=key[0], heading=key[1], rejection=str(error)), None
            else:
                yield metrics(kin, scene.robot_state, plan, cube, jaw), plan
        finally:
            p.grasp_candidates = saved_candidates


def main():
    node = p.ResetPickStart('yaw_sweep_preview')
    try:
        scene = node.scene()
        measured = held.read_gazebo_poses()
        seed, jaw = p.load_pick_inputs()
        scene.robot_state = p.state_at(scene.robot_state, INITIAL, jaw(1.))
        with (HERE / 'phase0.jsonl').open('x') as report:
            for yaw in range(-8, 9, 2):
                layout = deepcopy(measured)
                pose = layout[held.CUBE_ID]
                pose.position.x, pose.position.y = SUPPORT_XY
                pose.position.z = .05
                set_yaw(pose, yaw)
                results = [row for row, _ in candidates(node, scene, layout, seed, jaw)]
                print(json.dumps(dict(cube_yaw=yaw, candidates=results)), file=report, flush=True)
                passed = [(r['heading'], round(r['jaw_axis_yaw'], 3)) for r in results if 'rejection' not in r]
                print(yaw, passed, flush=True)
    finally:
        node.destroy_node()


if __name__ == '__main__':
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    try:
        main()
    finally:
        rclpy.shutdown()
