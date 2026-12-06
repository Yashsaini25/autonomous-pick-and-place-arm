"""A guarded three-cylinder demonstration with persistent Gazebo and MoveIt objects."""

import argparse
from copy import deepcopy
import fcntl
import json
import math
import os
from pathlib import Path
import sys
import time
from uuid import uuid4
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent / '2026-12-04_batch19'))
from evaluate import OPTIONS, init_ros, pilot, verify_runtime, w
import restart_recovery
from restore_cylinder_scene import Object, available_memory, live_restore
from robot_arm_control.planning_ground import ground_object, same_ground

ORDER = (14, 16, 13)
TABLE_GRID_M = .010
PICK_EDGE_MARGIN_M = .001
OBJECT_GAP_M = .006
TOLERANCE_M = .0001


def marked_table(spec):
    """Decorate the top visual of the original collision box."""
    if spec.name != w.c.TABLE:
        return w.sdf(spec)
    root = ET.fromstring(w.sdf(spec))
    link = root.find('model/link')
    visual = link.find('visual')
    material = visual.find('material')
    if material is None:
        material = ET.SubElement(visual, 'material')
    for tag in ('ambient', 'diffuse'):
        node = material.find(tag)
        if node is None:
            node = ET.SubElement(material, tag)
        node.text = '.19 .25 .31 1'
    thickness = float(visual.findtext('geometry/box/size').split()[2])
    visual.find('geometry/box/size').text = f'{spec.sizes[0]} {spec.sizes[1]} {thickness - .0002}'
    e = list(spec.sizes[:2])
    for direction in range(2):
        cross = 1 - direction
        for cell in range(-int((e[cross]/2-.002)/TABLE_GRID_M),
                          int((e[cross]/2-.002)/TABLE_GRID_M) + 1):
            stripe = ET.SubElement(link, 'visual', name=f'grid_{direction}_{cell}')
            offset = [0., 0., thickness/2 - .00005]
            offset[cross] = cell*TABLE_GRID_M
            ET.SubElement(stripe, 'pose').text = ' '.join(map(str, (*offset, 0, 0, 0)))
            box = ET.SubElement(ET.SubElement(stripe, 'geometry'), 'box')
            size = [.0007, .0007, .0001]
            size[direction] = e[direction]-.002
            ET.SubElement(box, 'size').text = ' '.join(map(str, size))
            mat = ET.SubElement(stripe, 'material')
            for tag in ('ambient', 'diffuse'):
                ET.SubElement(mat, tag).text = '.88 .92 .96 1' if cell == 0 else '.49 .57 .66 1'
    return ET.tostring(root, encoding='unicode')


def layout():
    config = w.load()
    samples = tuple(pilot.samples()[pilot.SEQUENCE.index(n)] for n in ORDER)
    fixed = w.objects(config)[:-1]
    objects = [pilot.mk_spec(sample, f'sorting_cylinder_demo_{n}_{uuid4().hex}')
               for n, sample in zip(ORDER, samples, strict=True)]
    table = fixed[0]
    cosine, sine = math.cos(table.yaw), math.sin(table.yaw)
    for i, obj in enumerate(objects):
        dx, dy = (obj.xyz[k] - table.xyz[k] for k in range(2))
        local = (cosine*dx+sine*dy, -sine*dx+cosine*dy)
        w.require(all(abs(x)+obj.sizes[1]+PICK_EDGE_MARGIN_M <= size/2
                      for x, size in zip(local, table.sizes[:2], strict=True)),
                  f'Sample {ORDER[i]} has insufficient pickup edge clearance')
        for prior in objects[:i]:
            w.require(math.dist(obj.xyz[:2], prior.xyz[:2]) >=
                      obj.sizes[1]+prior.sizes[1]+OBJECT_GAP_M,
                      'Cylinder spacing is below the 6 mm minimum edge gap')
    return config, samples, [*fixed, *objects]


def same_pose(observed, expected):
    angle = 2*math.acos(min(1., abs(sum(a*b for a,b in zip(
        w.quaternion(observed), w.quaternion(expected), strict=True)))))
    return math.dist(w.xyz(observed), w.xyz(expected)) <= TOLERANCE_M and angle <= .002


def check_scene(node, gz, specs, expected=None, *, saved_start=False, read_gazebo_names=None,
                read_gazebo_poses=None):
    scene = node.scene()
    world = {obj.id: obj for obj in scene.world.collision_objects}
    names = {spec.name for spec in specs}
    if read_gazebo_names is None:
        live_names = pilot.Backend(node, gz, fresh_readback=True).gazebo_names()
    else:
        available_memory()
        if node.memory_watch is not None:
            node.memory_watch.check()
        live_names = read_gazebo_names()
    ground = ground_object()
    w.require(live_names == names | {'ground_plane', 'robotic_arm'} and
              len(scene.world.collision_objects) == len(world) and
              set(world) == names | {ground.id} and same_ground(world[ground.id], ground),
              'Gazebo or MoveIt has missing, duplicate or unexpected scene objects')
    w.require(not scene.robot_state.attached_collision_objects,
              'Unexpected MoveIt attachment at a demonstration boundary')
    w.require(all(w.controller_states(node).get(name) == 'active' for name in w.CONTROLLERS),
              'A required controller is inactive')
    poses = (read_gazebo_poses(names) if read_gazebo_poses is not None
             else w.read_poses(w.GazeboNode(), names))
    for spec in specs:
        pose = poses[spec.name]
        w.require(same_pose(pose, world[spec.name].pose), f'Scene readback mismatch for {spec.name}')
        if expected is None:
            w.verify_pose(spec.name, pose, spec.xyz, spec.yaw)
        elif spec.name in expected:
            w.require(same_pose(pose, expected[spec.name]), f'Passive object moved: {spec.name}')
    if saved_start:
        arm, grip = w.OneCycle.joints(scene)
        w.require(max(abs(arm-w.c.reset.INITIAL)) <= .002 and max(abs(grip)) <= .002,
                  'Expected saved start and open gripper')
    node.actuator_guard.check()
    return scene, poses


def configure_private(preview, snapshot, passive_ids):
    """Explicitly replace passive poses in private requests; add each exactly once."""
    preview.live = deepcopy(snapshot)
    preview.replaced.update(passive_ids)
    preview.world = w.c.scene_with(preview.live, preview.table, omit=preview.replaced)
    preview.world.robot_state = preview.initial
    return [obj for obj in snapshot.world.collision_objects
            if obj.id in passive_ids or obj.id.startswith('sorting_bin_')]


class MultiCycle(w.OneCycle):
    def __init__(self, node, gz, output, config, index, samples, active, specs, snapshot, poses):
        super().__init__(node, gz, output, config, index, cylinder_id=active.name, samples=samples)
        self.all_specs = specs
        self.passive_poses = {name: pose for name, pose in poses.items() if name != active.name}
        passive_ids = {spec.name for spec in specs if spec.cylinder and spec.name != active.name}
        self.fixtures = configure_private(self.preview, snapshot, passive_ids)
        # Use the existing stationary-fixture check for every non-active cylinder.
        self.fixed.update({name: poses[name] for name in passive_ids})
        with self.trace.lock:
            self.trace.fixtures.update(passive_ids)
            self.trace.samples.clear()
            self.trace.fixture_poses.clear()
        self.record.update(identity=active.name, colour=active.color, sample=ORDER[index],
                           pickup_xyz_m=active.xyz, passive_cylinders=sorted(passive_ids))

    def wait_pose_boundary(self):
        self.phase = 'wait for complete stationary-object pose sample'
        deadline = time.monotonic() + 5.
        while time.monotonic() < deadline:
            self.node.actuator_guard.check()
            self.node.memory_watch.check()
            with self.trace.lock:
                if self.trace.samples and self.fixed.keys() <= self.trace.fixture_poses.keys():
                    break
            w.rclpy.spin_once(self.node, timeout_sec=.05)
        self.check_pose_feed(seated=True)

    def prepare(self):
        result = super().prepare()
        self.check_pose_feed(seated=True)
        return result

    def respawn_next(self, *, read_gazebo_names=None, read_gazebo_poses=None):
        self.phase = 'verify persistent scene after return'
        _, poses = check_scene(self.node, self.gz, self.all_specs, self.passive_poses, saved_start=True,
                               read_gazebo_names=read_gazebo_names, read_gazebo_poses=read_gazebo_poses)
        settled = poses[self.cylinder_id]
        gap, bottom, _ = w.geometry(settled, self.destination)
        w.require(gap >= 0 and abs(bottom-self.destination.floor_z_m) <= .001,
                  'Settled cylinder no longer satisfies bin containment at saved start')
        self.record['persistent_boundary'] = {'verified': True, 'scene_reset': False,
                                              'settled_xyz_m': w.xyz(settled)}
        self.save()
        return poses


def plan_demo(node, gz, specs, samples, root):
    scene, poses = check_scene(node, gz, specs)
    forecasts = []
    active_specs = [spec for spec in specs if spec.cylinder]
    # Reuse the same pickup and carry functions, with previous drops represented
    # by upright cylinders in a private copy. Actual pose is checked at execution.
    for i, (active, sample) in enumerate(zip(active_specs, samples, strict=True)):
        node.private_world = []
        preview = w.drop.Preview(node, cylinder_id=active.name, distance=False)
        passive = {spec.name for spec in active_specs if spec.name != active.name}
        fixtures = configure_private(preview, scene, passive)
        destination = next(spec for spec in specs if spec.floor_z_m is not None and spec.color == active.color)
        _, release, selection = w.candidate_planner.choose(
            preview, sample.x, sample.y, fixtures, destination, w.c, w.p,
            evidence_dir=root / f'plan_{i+1:02}_candidates',
            check=node.memory_watch.check, prepared={})
        node.private_world = []
        actual, _ = check_scene(node, gz, specs, poses)
        w.require(actual.allowed_collision_matrix == scene.allowed_collision_matrix,
                  'Planning modified the shared collision permissions')
        placed = next(obj for obj in scene.world.collision_objects if obj.id == active.name)
        placed.pose.position.x, placed.pose.position.y = release['target_x_m'], release['target_y_m']
        placed.pose.position.z = destination.floor_z_m + active.sizes[0]/2
        forecasts.append({'sample': ORDER[i], 'colour': active.color, 'identity':active.name,
                          'selection': selection, 'release_preview': release,
                          'private_settled_xyz_m': w.xyz(placed.pose)})
        pilot.atomic(root / 'planning.json', {'complete': len(forecasts) == len(samples), 'plans':forecasts})
    return poses


def execute_demo(node, gz, config, specs, samples, root, poses, journal):
    started = time.monotonic()
    for i, active in enumerate(spec for spec in specs if spec.cylinder):
        stage = {'sample': ORDER[i], 'colour': active.color, 'identity': active.name, 'result': 'RUNNING'}
        journal['objects'].append(stage)
        output = root / f'object_{i+1:02}.json'
        pilot.atomic(root / 'status.json', journal)
        cycle = None
        try:
            snapshot, boundary = check_scene(node, gz, specs, poses, saved_start=True)
            cycle = MultiCycle(node, gz, output, config, i, samples, active, specs, snapshot, boundary)
            cycle.wait_cancel_stationary()
            cycle.wait_pose_boundary()
            cycle.run()
            w.require(cycle.record['complete'], 'Motion protocol incomplete')
            _, poses = check_scene(node, gz, specs, cycle.passive_poses, saved_start=True)
            stage.update(result='COMPLETE', settled_xyz_m=w.xyz(poses[active.name]),
                         wall_s=cycle.record['cycle_timing']['wall_s'])
        except BaseException as error:
            stage.update(result='STOPPED', reason=str(error))
            if cycle:
                cycle.record['stop_reason'] = str(error)
            raise
        finally:
            if cycle:
                cycle.save()
                cycle.close()
            journal['sorting_wall_s'] = time.monotonic()-started
            pilot.atomic(root / 'status.json', journal)


def resume_specs(previous):
    old = json.loads((previous/'status.json').read_text())
    plan = json.loads((previous/'planning.json').read_text())
    first = json.loads((previous/'object_01.json').read_text())
    returned = json.loads((previous/'restart_return.json').read_text())
    w.require(old.get('state') == 'STOPPED' and len(old['objects']) == 1 and
              old.get('reason', '').startswith('Lost Gazebo feedback for sorting_cylinder_demo_') and
              not first['stages'] and plan['complete'] and returned['saved_start_error_rad'] <= .002,
              'Only the recorded pre-pickup subscription admission stop can be resumed')
    specs = [Object(**spec) for spec in json.loads((previous/'layout.json').read_text())['objects']]
    w.require([spec.name for spec in specs if spec.cylinder] ==
              [entry['identity'] for entry in plan['plans']], 'Saved identity order changed')
    return old['guard_session'], specs


def run(root, execute, previous=None):
    config, samples, specs = layout()
    if previous:
        previous_guard, specs = resume_specs(previous)
    lock_dir = ROOT / 'logs' / 'presentation-multi'
    lock_dir.mkdir(parents=True, exist_ok=True)
    with (lock_dir / '.runner.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        root.mkdir()  # Never overwrite evidence from an earlier invocation.
        journal = {'state':'SETUP', 'executing':execute, 'order':list(ORDER), 'objects':[]}
        if previous:
            journal['admission_from'] = str(previous)
        pilot.atomic(root / 'status.json', journal)
        pilot.atomic(root / 'layout.json', {'grid_spacing_m': TABLE_GRID_M,
                     'objects':[vars(spec) for spec in specs], 'order':list(ORDER)})
        watch = pilot.MemoryWatch(root/'memory.jsonl', lambda: journal['state'], rss_ceiling_mib=512)
        node = None
        try:
            watch.start()
            init_ros()
            node = w.PlanNode()
            node.memory_watch = watch
            guard = verify_runtime(node)
            journal['guard_session'] = guard.path.name
            gz = w.GazeboNode()
            if previous:
                w.require(guard.path.name == previous_guard, 'The previously checked world is no longer active')
                _, poses = check_scene(node, gz, specs, saved_start=True)
                journal['state'] = 'SORTING'
                execute_demo(node, gz, config, specs, samples, root, poses, journal)
                journal['state'] = 'COMPLETE'
                return
            backend = pilot.Backend(node, gz, fresh_readback=True)
            w.require(backend.gazebo_names() == {'robotic_arm', 'ground_plane'} and
                      not backend.moveit_names(), 'Multi-object setup requires a fresh empty Gazebo and MoveIt world')
            node.destroy_node()
            node = None
            w.rclpy.shutdown()
            live_restore(config, specs, False, sdf_factory=marked_table)
            journal['state'] = 'PLAN_ONLY'
            pilot.atomic(root / 'status.json', journal)
            init_ros()
            node = w.PlanNode()
            node.memory_watch = watch
            verify_runtime(node)
            poses = plan_demo(node, gz, specs, samples, root)
            if execute:
                journal['state'] = 'RETURN_TO_SAVED_START'
                pilot.atomic(root / 'status.json', journal)
                node.destroy_node()
                node = None
                w.rclpy.shutdown()
                restart_recovery.HERE = root
                restart_recovery.return_prepared_to_start(specs[-len(samples)].name, watch, specs)
                init_ros()
                node = w.PlanNode()
                node.memory_watch = watch
                verify_runtime(node)
                journal['state'] = 'SORTING'
                execute_demo(node, gz, config, specs, samples, root, poses, journal)
            journal['state'] = 'COMPLETE' if execute else 'PLAN_ONLY_PASSED'
        except BaseException as error:
            journal.update(state='STOPPED', reason=str(error))
            raise
        finally:
            pilot.atomic(root / 'status.json', journal)
            if node is not None:
                node.destroy_node()
            if w.rclpy.ok():
                w.rclpy.shutdown()
            watch.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--execute', action='store_true',
                        help='Only admit guarded motion after all three private plans pass')
    parser.add_argument('--resume-admission', type=Path,
                        help='Preserve and recheck the scene from the recorded pre-pickup admission stop')
    args = parser.parse_args()
    os.environ.update(OPTIONS)
    if args.resume_admission and not args.execute:
        parser.error('--resume-admission requires --execute')
    run(args.directory.resolve(), args.execute, args.resume_admission)
