"""Estimate gravity torques for already-previewed extended-grid bin sites."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OLD = ROOT / 'experiments/cylinder_sorting/2026-11-29_open_bins'
sys.path[:0] = [str(OLD), str(ROOT / 'experiments/cylinder_sorting/2026-11-27_plan_only'),
                str(ROOT / 'scripts')]
import bin_geometry as bins
import cylinder_preview as cylinder
import drop_preview
from sorting_layout import load, table_box

URDF = ROOT / 'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf'
GRAVITY = np.array((0., 0., -9.80665))
VERTICAL = np.array((0., 0., 1.))
AXIMUTHES = (180, 150, 120, 90, 210, 60, 240, 30, 270, 0, 300, 330)


def rpy_matrix(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
                     (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
                     (-sp, cp*sr, cp*cr)))


def origin(element):
    transform = np.eye(4)
    if element is not None:
        transform[:3, :3] = rpy_matrix([float(v) for v in element.get('rpy', '0 0 0').split()])
        transform[:3, 3] = [float(v) for v in element.get('xyz', '0 0 0').split()]
    return transform


def axis_rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    skew = np.array(((0., -z, y), (z, 0., -x), (-y, x, 0.)))
    return np.eye(3) + math.sin(angle)*skew + (1-math.cos(angle))*(skew@skew)


class GravityModel:
    def __init__(self):
        import xml.etree.ElementTree as ET
        self.root = ET.parse(URDF).getroot()
        self.links = {link.get('name'): link for link in self.root.findall('link')}
        self.joints = self.root.findall('joint')

    def moments(self, positions, payload_center=None, payload_mass=0.):
        transforms = {'world': np.eye(4)}
        ancestry = {'world': []}
        axes = {}
        origins = {}
        pending = list(self.joints)
        while pending:
            remaining = []
            advanced = False
            for joint in pending:
                parent = joint.find('parent').get('link')
                child = joint.find('child').get('link')
                if parent not in transforms:
                    remaining.append(joint)
                    continue
                frame = transforms[parent] @ origin(joint.find('origin'))
                name, kind = joint.get('name'), joint.get('type')
                if kind in ('revolute', 'continuous'):
                    local_axis = np.array([float(v) for v in joint.find('axis').get('xyz').split()])
                    axes[name] = frame[:3, :3] @ (local_axis / np.linalg.norm(local_axis))
                    origins[name] = frame[:3, 3].copy()
                    rotation = np.eye(4)
                    rotation[:3, :3] = axis_rotation(local_axis, positions[name])
                    frame = frame @ rotation
                transforms[child] = frame
                ancestors = ancestry[parent].copy()
                if kind in ('revolute', 'continuous'):
                    ancestors.append(name)
                ancestry[child] = ancestors
                advanced = True
            if not advanced:
                missing = [j.get('name') for j in remaining]
                raise ValueError(f'URDF joints could not be evaluated: {missing}')
            pending = remaining

        result = {name: 0. for name in ('joint_2', 'joint_3')}
        masses = []
        for name, link in self.links.items():
            inertial = link.find('inertial')
            if inertial is None or name not in transforms:
                continue
            mass = float(inertial.find('mass').get('value'))
            com = transforms[name] @ origin(inertial.find('origin'))
            point = com[:3, 3]
            masses.append((name, mass))
            force = mass * GRAVITY
            for joint_name in ('joint_2', 'joint_3'):
                if joint_name in ancestry[name]:
                    result[joint_name] += float(np.dot(axes[joint_name],
                        np.cross(point-origins[joint_name], force)))

        payload = {name: 0. for name in result}
        if payload_center is not None and payload_mass:
            force = payload_mass * GRAVITY
            for name in result:
                payload[name] = float(np.dot(axes[name],
                    np.cross(np.asarray(payload_center)-origins[name], force)))
        return result, payload, masses


def candidate_directions(ik, start):
    _, natural, *_ = ik.fk(start)
    axes = [natural, VERTICAL]
    for tilt in (10., 20., 30.):
        t = math.radians(tilt)
        axes.extend(np.array((math.cos(math.radians(angle))*math.sin(t),
                              math.sin(math.radians(angle))*math.sin(t), math.cos(t)))
                    for angle in AXIMUTHES)
    return axes


def recover_release(ik, start, source_z, row, directions):
    target = np.array((float(row['target_x_m']), float(row['target_y_m']), source_z))
    goal_tilt = float(row['release_tilt_deg'])
    goal_j2 = float(row['joint_2_deg'])
    choices = []
    # The map records the selected release tilt. Restrict IK recovery to the
    # corresponding axis family (plus the natural pickup axis), rather than
    # resolving unrelated orientations at every site.
    natural = directions[0]
    natural_tilt = math.degrees(math.acos(float(np.clip(natural[2], -1., 1.))))
    family = [d for d in directions if abs(
        math.degrees(math.acos(float(np.clip(d[2], -1., 1.))))-goal_tilt) <= 2.5]
    if abs(natural_tilt-goal_tilt) <= 2.5:
        family.append(natural)
    unique = []
    for direction in family:
        if not any(np.linalg.norm(direction-prior) < 1e-8 for prior in unique):
            unique.append(direction)
    for direction in unique:
        q = ik.solve(target, start, direction, iterations=20)
        center, axis, *_ = ik.fk(q)
        residual = float(np.linalg.norm(center-target))
        angle_error = math.degrees(math.acos(float(np.clip(axis @ direction, -1., 1.))))
        if residual > .00015 or angle_error > 1.:
            continue
        tilt = math.degrees(math.acos(float(np.clip(axis[2], -1., 1.))))
        j2_error = abs(math.degrees(q[1])-goal_j2)
        choices.append((j2_error + .02*abs(tilt-goal_tilt), j2_error, residual, q, center))
    if not choices:
        return None
    choices.sort(key=lambda item: item[:3])
    best = choices[0]
    if best[1] > 1.2:
        return None
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    import rclpy
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = cylinder.PlanNode()
    try:
        preview = drop_preview.Preview(node)
        source = next(p for p in cylinder.points() if p[:2] == (155, 65))
        pickup = preview.pickup(*source[2:])
        ik, start, held_state, _, _ = pickup
        source_center, *_ = ik.fk(start)
        directions = candidate_directions(ik, start)
        robot_state = drop_preview.P.joint_values(held_state)
        gravity = GravityModel()
        payload_mass = float(cylinder.ET.parse(cylinder.SWEEP_ROOT /
                             '2026-11-24_scene_restore/pick_cube_01.sdf')
                             .findtext('model/link/inertial/mass'))
        table_outline = bins.rectangle(*table_box(load()))
        candidates = []
        recovered = []
        with args.map.open(newline='') as source_csv:
            rows = list(csv.DictReader(source_csv))
        for row in rows:
            if row['full_preview'] != 'True' or float(row['bin_table_gap_mm']) < 15:
                continue
            if float(row.get('saved_start_arm_clearance_lower_bound_mm') or 0.) < 40:
                continue
            drop_preview.c.memory_check()
            candidate = dict(radius_mm=int(row['radius_mm']), azimuth_deg=int(row['azimuth_deg']),
                             x_m=float(row['x_m']), y_m=float(row['y_m']),
                             map_joint2_deg=float(row['joint_2_deg']),
                             release_tilt_deg=float(row['release_tilt_deg']),
                             map_clearance_mm=float(row['bin_table_gap_mm']))
            recovered_pose = recover_release(ik, start, source_center[2], row, directions)
            if recovered_pose is None:
                candidate['gravity_recovery'] = 'no matching release IK branch'
                recovered.append(candidate)
                continue
            _, j2_error, residual, q, center = recovered_pose
            positions = robot_state.copy()
            positions.update(dict(zip(drop_preview.P.ARM, q, strict=True)))
            arm, payload, masses = gravity.moments(positions, center, payload_mass)
            bin_yaw = math.radians(-10.)
            candidate.update(
                gravity_recovery='matched release IK branch',
                release_joints_rad=[float(v) for v in q],
                recovered_joint2_difference_deg=float(j2_error),
                ik_residual_mm=float(residual*1000),
                release_center_xyz_m=[float(v) for v in center],
                urdf_arm_joint2_moment_nm=arm['joint_2'],
                urdf_arm_joint3_moment_nm=arm['joint_3'],
                cylinder_joint2_addition_nm=payload['joint_2'],
                cylinder_joint3_addition_nm=payload['joint_3'],
                total_joint2_moment_nm=arm['joint_2']+payload['joint_2'],
                total_joint3_moment_nm=arm['joint_3']+payload['joint_3'],
                total_urdf_link_mass_kg=sum(m for _, m in masses),
                bin_yaw_deg=-10.,
                bin_table_gap_mm=bins.planar_gap(
                    bins.footprint((candidate['x_m'], candidate['y_m']), bin_yaw),
                    table_outline)*1000,
                saved_arm_clearance_lower_bound_mm=float(
                    row['saved_start_arm_clearance_lower_bound_mm']),
            )
            candidates.append(candidate)
        candidates.sort(key=lambda row: (row['radius_mm'], row['azimuth_deg']))
        report = dict(urdf=URDF.relative_to(ROOT).as_posix(),
                      note='Signed static moments use URDF inertial masses and world gravity; '
                           'cylinder payload is reported separately and then added.',
                      payload_mass_kg=payload_mass,
                      geometry_candidate_count=len(candidates)+len(recovered),
                      matched_release_posture_count=len(candidates),
                      posture_recovery_failures=recovered,
                      candidates=candidates)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps({k:v for k,v in report.items() if k != 'candidates'}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
