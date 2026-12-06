#!/usr/bin/env python3
"""Restore an approved sorting layout or print the complete dry-run definition."""

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import sys
import time
from xml.etree import ElementTree as ET

from sorting_layout import (BLOCK_SIZE, CONFIG, CYLINDER_ID, OLD_CUBE, OLD_DEST,
                            OLD_PICK, ROOT, TABLE_ID, arc_distance, load, table_box)
from sorting_sampler import COLORS, SortingSampler

sys.path.insert(0, str(ROOT / 'experiments/cylinder_sorting/2026-11-29_open_bins'))
import bin_geometry as bins

ARCHIVE = ROOT / 'experiments/yaw_sweep/2026-11-24_scene_restore'
WORLD = '/world/empty'
TOLERANCE = .0001
JOINT_DRIFT_TOLERANCE = .0001
LIMIT_GRIPPER_DRIFT_TOLERANCE = .001
LIMIT_GRIPPER_JOINTS = {'gripper_joint_1', 'gripper_joint_3', 'gripper_guide_right_joint'}
_last_memory_warning = 0.0


class LoggedStream:
    def __init__(self, console, log):
        self.console, self.log = console, log

    def write(self, text):
        self.log.write(text)
        return self.console.write(text)

    def flush(self):
        self.log.flush()
        self.console.flush()


@dataclass(frozen=True)
class Object:
    name: str
    xyz: tuple
    yaw: float
    sizes: tuple
    cylinder: bool = False
    color: str | None = None
    floor_z_m: float | None = None


def available_memory():
    global _last_memory_warning
    memory = next(int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()
                  if line.startswith('MemAvailable:'))
    if memory < 1048576:
        raise RuntimeError('Available memory is below 1 GiB. Free memory and review the scene before retrying.')
    if memory < 1572864 and time.monotonic() - _last_memory_warning >= 30.:
        print('Warning: available memory is below 1.5 GiB.', file=sys.stderr, flush=True)
        _last_memory_warning = time.monotonic()


def objects(config, x=None, y=None, color=None):
    sample = SortingSampler(config['baskets']).draw()
    if (x is None) != (y is None):
        raise ValueError('Supply both --x and --y in metres, or omit both to use the first seeded draw.')
    if x is None:
        x, y = sample.x, sample.y
    if not all(map(math.isfinite, (x, y))) or arc_distance(x, y) > 1e-8:
        raise ValueError('The cylinder XY is outside the verified pick region. Choose a point inside the arc.')
    xyz, sizes, yaw = table_box(config)
    result = [Object(TABLE_ID, xyz, yaw, sizes)]
    table_outline = bins.rectangle(xyz, sizes, yaw)
    floor = config['bin']['floor_z_m']
    yaws = config['bin'].get('yaw_deg', {})
    bins.parts(floor)
    sites = []
    for key in COLORS:
        site = config['baskets'][key]
        if site is None:
            continue
        bx, by = site
        if not all(map(math.isfinite, (bx, by))):
            raise ValueError(f'The {key} bin coordinates must be finite.')
        yaw = math.radians(yaws.get(key, 0.))
        if not math.isfinite(yaw):
            raise ValueError(f'The {key} bin yaw must be finite.')
        outline = bins.footprint((bx, by), yaw)
        if any(bins.planar_gap(outline, old) < bins.GAP - 1e-10 for old in sites):
            raise ValueError(f'The {key} bin needs at least 15 mm clearance to every other bin.')
        if bins.planar_gap(outline, table_outline) < bins.GAP - 1e-10:
            raise ValueError(f'The {key} bin needs at least 15 mm clearance to the table.')
        sites.append(outline)
        result.append(Object(f'sorting_bin_{key}', (bx, by, 0.),
                             yaw, (bins.OUTER, bins.OUTER, bins.RIM), color=key, floor_z_m=floor))
    result.append(Object(CYLINDER_ID, (x, y, .050), 0., (.020, .010), cylinder=True,
                         color=color or sample.color))
    return result


def sdf(obj):
    if obj.floor_z_m is not None:
        return bins.sdf(obj.name, obj.xyz[:2], obj.color, obj.floor_z_m, obj.yaw)
    path = bins.CYLINDER_SDF if obj.cylinder else ARCHIVE / 'place_cube_support_01.sdf'
    root = ET.parse(path).getroot()
    model = root.find('model')
    model.set('name', obj.name)
    model.find('pose').text = ' '.join(map(str, (*obj.xyz, 0, 0, obj.yaw)))
    link = model.find('link')
    if not obj.cylinder:
        for part in ('collision', 'visual'):
            link.find(f'{part}/geometry/box/size').text = ' '.join(map(str, obj.sizes))
    if obj.color:
        visual = link.find('visual')
        material = visual.find('material')
        if material is None:
            material = ET.SubElement(visual, 'material')
        for name in ('ambient', 'diffuse'):
            tag = material.find(name)
            if tag is None:
                tag = ET.SubElement(material, name)
            tag.text = bins.PALETTE[obj.color]
    return ET.tostring(root, encoding='unicode')


def verify_pose(name, measured, xyz, yaw):
    q = measured.orientation
    vector = (q.x, q.y, q.z, q.w)
    position = (measured.position.x, measured.position.y, measured.position.z)
    if not all(map(math.isfinite, (*position, *vector))) or not math.isclose(
            math.fsum(v*v for v in vector), 1., abs_tol=1e-6):
        raise RuntimeError(f'{name} returned an invalid pose. Inspect both scenes before retrying.')
    dot = abs(q.z * math.sin(yaw/2) + q.w * math.cos(yaw/2))
    angle = 2 * math.acos(min(1., dot))
    error = math.dist(position, xyz)
    if error > TOLERANCE or angle > .002:
        raise RuntimeError(f'{name} readback differs by {1000*error:.3f} mm or {angle:.6f} rad. '
                           'Inspect both scenes before retrying.')
    print(f'{name}: XYZ {measured.position.x:.7f} {measured.position.y:.7f} '
          f'{measured.position.z:.7f} m, quaternion {q.x:.7f} {q.y:.7f} {q.z:.7f} {q.w:.7f}')


def live_restore(config, specs, replace, *, sdf_factory=sdf, bin_collision=None, fresh_readback=False):
    sys.path.insert(0, str(ROOT / 'src/robot_arm_control'))
    sys.path.insert(0, str(ROOT / 'experiments/yaw_sweep'))
    import rclpy
    from geometry_msgs.msg import Pose
    from gz.msgs.boolean_pb2 import Boolean
    from gz.msgs.entity_pb2 import Entity
    from gz.msgs.entity_factory_pb2 import EntityFactory
    from gz.transport import Node
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
    from shape_msgs.msg import SolidPrimitive
    from robot_arm_control import plan_measured_pick as pick
    from robot_arm_control.planning_ground import ground_object, same_ground
    from robot_arm_control.reset_pick_start import INITIAL, ResetPickStart
    from restore_scene import read_poses
    from sim_probe import CONTROLLERS, controller_states, gazebo_models, moveit_scene

    def collision_object(spec, measured=None):
        if spec.floor_z_m is not None:
            obj = (bin_collision(spec) if bin_collision else
                   bins.collision_object(spec.name, spec.xyz[:2], spec.floor_z_m, spec.yaw))
        else:
            obj = CollisionObject(id=spec.name, operation=CollisionObject.ADD)
            obj.header.frame_id = 'world'
            obj.pose = Pose()
            obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = spec.xyz
            obj.pose.orientation.z, obj.pose.orientation.w = math.sin(spec.yaw/2), math.cos(spec.yaw/2)
            geometry = SolidPrimitive.CYLINDER if spec.cylinder else SolidPrimitive.BOX
            obj.primitives = [SolidPrimitive(type=geometry, dimensions=list(spec.sizes))]
            offset = Pose()
            offset.orientation.w = 1.
            obj.primitive_poses = [offset]
        if measured is not None:
            for key in 'xyz':
                setattr(obj.pose.position, key, getattr(measured.position, key))
            for key in 'xyzw':
                setattr(obj.pose.orientation, key, getattr(measured.orientation, key))
        return obj

    def checked_request(gz, service, message, kind):
        available_memory()
        ok, result = gz.request(f'{WORLD}/{service}', message, kind, Boolean, 5000)
        if not ok or not result.data:
            raise RuntimeError(f'Gazebo did not confirm {service} for {message.name}. '
                               'Run status.sh to verify the current world before retrying.')

    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = ResetPickStart('restore_sorting_scene')
    try:
        available_memory()
        gz = Node()
        before = moveit_scene(node)
        initial_controllers = controller_states(node)
        if any(initial_controllers.get(name) != 'active' for name in CONTROLLERS):
            raise RuntimeError('The three controllers must be active. Run status.sh and check the robot-stack log.')
        names = gazebo_models(gz)
        tracked = {o.id for o in before.world.collision_objects}
        if before.robot_state.attached_collision_objects:
            raise RuntimeError('MoveIt has an attached object. Release and inspect it in a separately approved operation.')
        if not replace and (names | tracked) & {OLD_CUBE, OLD_PICK}:
            raise RuntimeError('The cube scene is still present. Use a fresh empty world or explicitly authorize --replace-cube.')
        remove = {OLD_CUBE, OLD_PICK} if replace else set()
        if OLD_DEST in names | tracked:
            # Scene provenance fixes the old support's dimensions. Use its
            # actual Gazebo pose rather than its nominal stored coordinates.
            if OLD_DEST not in names:
                raise RuntimeError('The old destination is missing in Gazebo. Reconcile the two scenes first.')
            old = read_poses(gz, {OLD_DEST})[OLD_DEST]
            old_box = Pose()
            for key in 'xyz':
                setattr(old_box.position, key, getattr(old.position, key))
            for key in 'xyzw':
                setattr(old_box.orientation, key, getattr(old.orientation, key))
            import numpy as np
            old_transform = pick.pose_transform(old_box)

            def overlaps_old(spec):
                fixture = collision_object(spec)
                transform = pick.pose_transform(fixture.pose)
                half = np.array(BLOCK_SIZE)/2
                if spec.cylinder:
                    center = old_transform[:3, :3].T @ (transform[:3, 3] - old_transform[:3, 3])
                    return (abs(center[2]) < half[2] + spec.sizes[0]/2 - 1e-9
                            and np.linalg.norm(np.maximum(abs(center[:2]) - half[:2], 0.)) < spec.sizes[1])
                return any(pick.box_separation(old_transform, half, transform @ pick.pose_transform(offset),
                                               np.array(part.dimensions)/2) < 0
                           for part, offset in zip(fixture.primitives, fixture.primitive_poses, strict=True))

            if any(overlaps_old(spec) for spec in specs):
                if not replace:
                    raise RuntimeError('The old destination intersects the sorting layout. Reconcile it before starting a fresh scene.')
                remove.add(OLD_DEST)

        ground = ground_object()
        original_ground = next((item for item in before.world.collision_objects if item.id == ground.id), None)
        if original_ground is not None and not same_ground(original_ground, ground):
            raise RuntimeError('The existing MoveIt ground differs from the verified definition. Reconcile it before restoring.')
        from copy import deepcopy
        hypothetical = deepcopy(before)
        new_ids = {item.name for item in specs}
        hypothetical.world.collision_objects = [item for item in hypothetical.world.collision_objects
                                                if item.id not in remove | new_ids]
        hypothetical.world.collision_objects.extend(collision_object(obj) for obj in specs)
        if original_ground is None:
            hypothetical.world.collision_objects.append(ground)
        _, jaw = pick.load_pick_inputs()
        saved = pick.state_at(before.robot_state, INITIAL, jaw(1.))
        model, _ = pick.held.load_models(node.call, saved)
        local = pick.local_scene(hypothetical, model)
        if not all(pick.clear(local, state) for state in (saved, before.robot_state)):
            raise RuntimeError('MoveIt predicts a collision at saved start or the live arm pose. Review the layout before any scene change.')
        for spec in specs:
            if spec.floor_z_m is not None:
                envelope = {'size': spec.sizes} if bin_collision else {}
                distance = bins.saved_arm_clearance(pick, model, before, saved, spec.xyz[:2], spec.yaw,
                                                    **envelope)
                if distance < .040:
                    raise RuntimeError(f'{spec.name} has only {1000*distance:.2f} mm confirmed saved-start '
                                       'arm clearance. Correct the layout.')

        existing = new_ids & names
        if existing:
            existing_poses = read_poses(gz, existing)
            for spec in specs:
                if spec.name in existing:
                    verify_pose(spec.name, existing_poses[spec.name], spec.xyz, spec.yaw)
        for name in sorted(remove & names):
            checked_request(gz, 'remove', Entity(name=name, type=Entity.MODEL), Entity)
        for item in specs:
            if item.name not in existing:
                req = EntityFactory(name=item.name, sdf=sdf_factory(item), allow_renaming=False)
                checked_request(gz, 'create', req, EntityFactory)

        available_memory()
        start = time.monotonic()
        read_poses(gz, new_ids, settle_seconds=3.)
        time.sleep(max(0., 3. - (time.monotonic() - start)))
        measured = read_poses(Node() if fresh_readback else gz, new_ids)
        if (remove or not fresh_readback) and gazebo_models(Node() if fresh_readback else gz) & remove:
            raise RuntimeError('A removed Gazebo object still exists. Inspect the Gazebo log before retrying.')
        print('Independent Gazebo readback')
        for spec in specs:
            verify_pose(spec.name, measured[spec.name], spec.xyz, spec.yaw)

        available_memory()
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [
            CollisionObject(id=name, operation=CollisionObject.REMOVE) for name in sorted(remove & tracked)]
        request.scene.world.collision_objects.extend(collision_object(spec, measured[spec.name]) for spec in specs)
        if original_ground is None:
            request.scene.world.collision_objects.append(ground)
        if not node.call(ApplyPlanningScene, '/apply_planning_scene', request).success:
            raise RuntimeError('MoveIt rejected the scene update. The Gazebo changes may already exist. Inspect both scenes before retrying.')
        after = moveit_scene(node)
        objects_after = {obj.id: obj for obj in after.world.collision_objects}
        if remove & objects_after.keys() or not new_ids <= objects_after.keys():
            raise RuntimeError('MoveIt returned an unexpected object list. Inspect both scenes before proceeding.')
        print('Independent MoveIt readback')
        for spec in specs:
            synced_object = objects_after[spec.name]
            expected = collision_object(spec, measured[spec.name])
            if (synced_object.header.frame_id != 'world' or
                    synced_object.primitives != expected.primitives or
                    len(synced_object.primitive_poses) != len(expected.primitive_poses)):
                raise RuntimeError(f'{spec.name} collision geometry differs after MoveIt sync.')
            for actual, target in zip(synced_object.primitive_poses, expected.primitive_poses, strict=True):
                alignment = abs(math.fsum(getattr(actual.orientation, key) *
                                          getattr(target.orientation, key) for key in 'xyzw'))
                if (math.dist((actual.position.x, actual.position.y, actual.position.z),
                              (target.position.x, target.position.y, target.position.z)) > TOLERANCE or
                        2*math.acos(min(1., alignment)) > .002):
                    raise RuntimeError(f'{spec.name} collision offsets differ after MoveIt sync.')
            synced = synced_object.pose
            verify_pose(spec.name, synced, spec.xyz, spec.yaw)
            if math.dist([getattr(synced.position, axis) for axis in 'xyz'],
                         [getattr(measured[spec.name].position, axis) for axis in 'xyz']) > TOLERANCE:
                raise RuntimeError(f'{spec.name} differs between Gazebo and MoveIt by more than 0.1 mm. '
                                   'Keep the arm still and inspect both scenes.')
        validity = GetStateValidity.Request(robot_state=saved)
        response = node.call(GetStateValidity, '/check_state_validity', validity)
        if not response.valid or not pick.clear(pick.local_scene(after, model), saved):
            for contact in response.contacts:
                print(f'MoveIt contact {contact.contact_body_1} / {contact.contact_body_2}.')
            raise RuntimeError('MoveIt reports a collision at saved start after sync. Keep the arm still and inspect the scene.')
        print('MoveIt reported a valid saved start with no collisions.')
        a, b = pick.joint_values(before.robot_state), pick.joint_values(after.robot_state)
        final_controllers = controller_states(node)
        joint_deltas = {name: b[name] - a[name] for name in (*pick.ARM, *pick.GRIPPER)}
        errors = [max(abs(joint_deltas[n]) for n in names) for names in (pick.ARM, pick.GRIPPER)]
        changed_controllers = final_controllers != initial_controllers
        thresholds = {name: (LIMIT_GRIPPER_DRIFT_TOLERANCE if name in LIMIT_GRIPPER_JOINTS
                             else JOINT_DRIFT_TOLERANCE) for name in joint_deltas}
        print('Joint drift guard measurements:')
        for name in (*pick.ARM, *pick.GRIPPER):
            print(f'Joint {name}: before {a[name]:.9f} rad, after {b[name]:.9f} rad, '
                  f'delta {joint_deltas[name]:+.9f} rad, threshold {thresholds[name]:.7f} rad.')
        print(f'Controller states before: {json.dumps(initial_controllers, sort_keys=True)}')
        print(f'Controller states after:  {json.dumps(final_controllers, sort_keys=True)}')
        if any(abs(joint_deltas[n]) > thresholds[n] for n in joint_deltas) or changed_controllers:
            raise RuntimeError('Joint or controller state changed during restoration. Keep the arm still and inspect status.')
        available_memory()
        print(f'Sorting scene verified. Arm drift {errors[0]:.7f} rad, gripper drift {errors[1]:.7f} rad. Controllers unchanged.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=CONFIG)
    parser.add_argument('--x', type=float)
    parser.add_argument('--y', type=float)
    parser.add_argument('--color', choices=COLORS)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--dry-run', action='store_true')
    mode.add_argument('--check-config', action='store_true')
    parser.add_argument('--replace-cube', action='store_true')
    args = parser.parse_args()
    config = load(args.config)
    specs = objects(config, args.x, args.y, args.color)
    missing = [color for color, xy in config['baskets'].items() if xy is None]
    if args.dry_run:
        print(f'Open bins have 70 mm outer width, 5 mm walls, a 40 mm rim and '
              f'a {1000*config["bin"]["floor_z_m"]:.1f} mm floor.')
        print(json.dumps([item.__dict__ for item in specs], indent=2))
        for item in specs:
            print(sdf(item))
        print(f'Unassigned bin colors: {", ".join(missing) or "none"}')
        print('Would remove the cube and its support, plus a conflicting old destination.'
              if args.replace_cube else 'Would restore the sorting objects in a fresh scene.')
        if len(missing) > 1:
            print('Live restoration is blocked. Configure at least two verified open-bin sites.')
        return
    if len(missing) > 1:
        raise ValueError('At least two verified open-bin sites are required. Check the drop map and update the layout YAML.')
    if specs[-1].color in missing:
        raise ValueError('The cylinder color needs a verified open bin before live restoration.')
    if args.check_config:
        print('Sorting layout definitions are ready.')
        return
    live_restore(config, specs, args.replace_cube)


if __name__ == '__main__':
    from contextlib import redirect_stdout, redirect_stderr
    try:
        directory = Path(os.environ.get('SORTING_LOG_DIR', ROOT / 'logs'))
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        filename = directory / f'restore-cylinder-{stamp}-{os.getpid()}.log'
        with filename.open('w', buffering=1) as log, \
             redirect_stdout(LoggedStream(sys.stdout, log)), \
             redirect_stderr(LoggedStream(sys.stderr, log)):
            print(f'Log: {filename}')
            try:
                main()
            except (RuntimeError, ValueError, TimeoutError, OSError, ImportError, KeyError) as error:
                print(f'Scene restore failed: {error} Review this log and run scripts/status.sh before retrying.',
                      file=sys.stderr)
                sys.exit(1)
    except (RuntimeError, ValueError, TimeoutError, OSError, ImportError, KeyError) as error:
        print(f'Could not initialize the scene-restore log: {error} Choose a writable SORTING_LOG_DIR.',
              file=sys.stderr)
        sys.exit(1)
