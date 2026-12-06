"""Stage, privately plan and qualify the integrated Gazebo workstation."""

import argparse
from copy import deepcopy
import fcntl
import json
import math
import os
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent/'2026-12-06_presentation_multi_object'))
from demo import (OPTIONS, MultiCycle, check_scene, configure_private, init_ros,
                  live_restore, pilot, restart_recovery, verify_runtime, w)
from layout import (PICK, MARKERS, PICKUPS, SLOT_RELEASE, SLOT_SETTLE, Object,
                    bins, build, make_sdf, tray_collision, validate, wall_clearance)

FALL_RADIUS = math.sqrt(2)*.010
SETTLED_RADIUS = .010*(1. + math.sin(math.radians(3.)))
PASSIVE_CLEARANCE = .002


class Placement:
    def __init__(self, slot, identity, occupied):
        self.slot = slot
        self.identity = identity
        self.occupied = occupied
        self.outline = bins.rectangle(slot.tray.xyz, slot.tray.sizes)

    def check_release(self, center):
        xy = center[:2]
        if (math.dist(xy, self.slot.xy) > SLOT_RELEASE or
                wall_clearance(self.slot.tray, xy, FALL_RADIUS + SLOT_SETTLE) < PASSIVE_CLEARANCE):
            raise w.c.Rejected(f'{self.slot.key}: release footprint exceeds the certified slot envelope')
        required = FALL_RADIUS + SETTLED_RADIUS + SLOT_SETTLE + PASSIVE_CLEARANCE
        if any(math.dist(xy, other) < required for other in self.occupied):
            raise w.c.Rejected(f'{self.slot.key}: measured or projected occupancy is inside the fall clearance')

    def check_settled(self, pose):
        x, y, z = w.xyz(pose)
        qx, qy, _, _ = w.quaternion(pose)
        projection = 1. - 2.*(qx*qx + qy*qy)
        w.require(math.dist((x,y), self.slot.xy) <= SLOT_SETTLE and
                  projection >= math.cos(math.radians(3.)) and
                  abs(z - self.slot.tray.floor_z_m - .010) <= .001 and
                  wall_clearance(self.slot.tray, (x,y), SETTLED_RADIUS) >= PASSIVE_CLEARANCE and
                  all(math.dist((x,y), other) >= 2*SETTLED_RADIUS + PASSIVE_CLEARANCE
                      for other in self.occupied),
                  f'{self.slot.key}: settled object fails slot, upright, floor or clearance limits')

    def check_return(self, preview, carried_scene, end, center):
        scene = deepcopy(carried_scene)
        scene.robot_state = w.p.state_at(scene.robot_state, end, preview.jaw(1.))
        scene.robot_state.attached_collision_objects = []
        cylinder = w.c.cylinder(float(center[0]), float(center[1]))
        cylinder.id = self.identity
        cylinder.pose.position.z = self.slot.tray.floor_z_m + .010
        scene.world.collision_objects.append(cylinder)
        # MoveGroup needs the same forecast occupancy as local collision replay.
        old_private = preview.node.private_world
        preview.node.private_world = list(scene.world.collision_objects)
        try:
            planning_cycle = w.OneCycle.__new__(w.OneCycle)
            planning_cycle.node = preview.node
            planning_cycle.preview = preview
            planning_cycle.cylinder_id = self.identity
            planning_cycle.execution_distances = False
            _, retreat, path, check_retreat, risen = planning_cycle.plan_staged_return(scene)
            checker = w.drop.ContactCheck(w.p.local_scene(risen, preview.model), distance=False)

            def inspect(check, state, q):
                if abs(q[0]) >= 1.5708-math.radians(1.):
                    raise w.c.Rejected('Retreat or return approaches the joint 1 limit')
                check(w.p.state_at(state, q))

            w.p.replay(retreat, lambda q: inspect(check_retreat, scene.robot_state, q), .50, 1.)
            path.points[-1].velocities = [0.] * len(path.points[-1].velocities)
            path, scale, _ = w.scaled_timing(path, .30, .60, .1)
            w.p.replay(path, lambda q: inspect(checker, risen.robot_state, q),
                       .30, .60, .02*min(1., scale))
        except RuntimeError as error:
            if isinstance(error, w.c.Rejected):
                raise
            if str(error).startswith(('The 40 mm retreat failed', 'Timed path exceeds',
                                      'Transit failed validation:')):
                raise w.c.Rejected(str(error)) from error
            raise
        finally:
            preview.node.private_world = old_private


class Preview(w.drop.Preview):
    def select(self, snapshot, specs, placement):
        self.placement = placement
        self.table = next(obj for obj in snapshot.world.collision_objects if obj.id == PICK.name)
        self.table_outline = bins.rectangle(PICK.xyz, PICK.sizes)
        passive = {item.name for item in specs if item.cylinder and item.name != self.cylinder_id}
        return configure_private(self, snapshot, passive)

    def evaluate(self, location, pickup, extra_objects=(), yaw=0.):
        return super().evaluate(location, pickup, extra_objects, yaw, placement=self.placement)

    def check_prepared_carry(self, scene, ik, start, path, planned, destination):
        record = super().check_prepared_carry(scene, ik, start, path, planned, destination)
        self.placement.check_release(ik.fk(path.points[-1].positions)[0])
        return record


class Cycle(MultiCycle):
    def __init__(self, node, gz, output, config, index, samples, active, specs, snapshot, poses, placement):
        fixtures = [item for item in specs if not item.cylinder]
        w.OneCycle.__init__(self, node, gz, output, config, index, cylinder_id=active.name,
                            samples=samples, specs=[*fixtures, active])
        self.all_specs = specs
        self.passive_poses = {name: pose for name, pose in poses.items() if name != active.name}
        self.placement = placement
        self.destination = placement.slot.destination
        self.preview = Preview(node, cylinder_id=active.name, distance=False)
        self.fixtures = self.preview.select(snapshot, specs, placement)
        self.fixed.update(self.passive_poses)
        with self.trace.lock:
            self.trace.fixtures.update(self.passive_poses)
            self.trace.samples.clear()
            self.trace.fixture_poses.clear()
        self.record.update(identity=active.name, colour=active.color, source=PICKUPS[index][0],
                           slot=placement.slot.key, pickup_xyz_m=active.xyz)

    def validate_release(self, pose):
        self.placement.check_release(w.xyz(pose))

    def validate_settled(self, pose):
        self.placement.check_settled(pose)

    def respawn_next(self):
        super().respawn_next()
        _, poses = check_scene(self.node, self.gz, self.all_specs, self.passive_poses, saved_start=True)
        self.validate_settled(poses[self.cylinder_id])


def select_slot(active, slots, occupied, key):
    same_color = {slot.key: slot for slot in slots[active.color]}
    w.require(key in same_color and key not in occupied,
              f'Planned slot {key} is occupied or has the wrong colour')
    return Placement(same_color[key], active.name,
                     [xy for used, xy in occupied.items() if used in same_color])


def plan(node, gz, specs, samples, slots, root):
    scene, poses = check_scene(node, gz, specs)
    occupied, forecasts, rejections = {}, [], []
    for i, (active, sample) in enumerate(zip((item for item in specs if item.cylinder), samples, strict=True)):
        available = [slot for slot in slots[active.color] if slot.key not in occupied]
        w.require(available, f'No vacant {active.color} placement slot')
        # Use the five-cylinder run to test the second green position, since
        # the three-cylinder qualification already tests the first.
        if len(samples)==5 and active.color=='green':
            available.reverse()
        for slot in available:
            placement = select_slot(active, slots, occupied, slot.key)
            preview = Preview(node, cylinder_id=active.name, distance=False)
            fixtures = preview.select(scene, specs, placement)
            try:
                _, release, selection = w.candidate_planner.choose(
                    preview, sample.x, sample.y, fixtures, slot.destination, w.c, w.p,
                    evidence_dir=root/f'plan_{i+1:02}_{slot.key}_candidates', prepared={},
                    check=lambda: (node.actuator_guard.check(), node.memory_watch.check()))
                break
            except w.candidate_planner.PlanningExhausted as error:
                rejections.append(dict(identity=active.name, slot=slot.key, reason=str(error)))
                pilot.atomic(root/'planning-rejections.json', rejections)
                if slot is available[-1] or not w.rclpy.ok():
                    raise
                check_scene(node, gz, specs, poses)
            finally:
                node.private_world = []
        actual, _ = check_scene(node, gz, specs, poses)
        w.require(actual.allowed_collision_matrix == scene.allowed_collision_matrix,
                  'Planning modified shared collision permissions')
        placed = next(obj for obj in scene.world.collision_objects if obj.id == active.name)
        xy = (release['target_x_m'], release['target_y_m'])
        placed.pose = w.c.pose(*xy, placement.slot.tray.floor_z_m+.010)
        occupied[placement.slot.key] = xy
        forecasts.append(dict(identity=active.name, slot=placement.slot.key, source=PICKUPS[i][0],
                              release=release, selection=selection, private_return_checked=True,
                              private_settled_xyz_m=w.xyz(placed.pose)))
        pilot.atomic(root/'planning.json', dict(complete=len(forecasts)==len(samples), plans=forecasts))
    return poses


def execute(node, gz, config, specs, samples, slots, root, poses, journal, forecasts):
    started = time.monotonic()
    occupied = {}
    for i, active in enumerate(item for item in specs if item.cylinder):
        placement = select_slot(active, slots, occupied, forecasts[i]['slot'])
        stage = dict(identity=active.name, source=PICKUPS[i][0], colour=active.color,
                     slot=placement.slot.key, result='RUNNING')
        journal['objects'].append(stage)
        pilot.atomic(root/'status.json', journal)
        cycle = None
        try:
            scene, boundary = check_scene(node, gz, specs, poses, saved_start=True)
            cycle = Cycle(node, gz, root/f'object_{i+1:02}.json', config, i, samples,
                          active, specs, scene, boundary, placement)
            cycle.wait_cancel_stationary()
            cycle.wait_pose_boundary()
            cycle.run()
            w.require(cycle.record['complete'], 'Motion protocol incomplete')
            _, poses = check_scene(node, gz, specs, cycle.passive_poses, saved_start=True)
            settled = w.xyz(poses[active.name])
            occupied[placement.slot.key] = settled[:2]
            stage.update(result='COMPLETE', settled_xyz_m=settled,
                         wall_s=cycle.record['cycle_timing']['wall_s'])
        except BaseException as error:
            stage.update(result='STOPPED', reason=str(error))
            if cycle is not None:
                cycle.record['stop_reason'] = str(error)
            raise
        finally:
            if cycle is not None:
                cycle.save()
                cycle.close()
            journal['sorting_wall_s'] = time.monotonic()-started
            journal['occupancy'] = occupied
            pilot.atomic(root/'status.json', journal)


def run(root, count, qualify_from, execute_plan, resume_from=None):
    config, specs, samples, slots = build(count)
    validate(specs, slots)
    slot_metadata = {key: [dict(key=s.key, xy=list(s.xy)) for s in value]
                     for key,value in slots.items()}
    if count == 5 and execute_plan:
        w.require(qualify_from is not None and qualify_from.resolve() != root,
                  'Five cylinders require a completed three-cylinder workstation qualification')
        prior = json.loads((qualify_from/'status.json').read_text())
        w.require(prior['state'] == 'COMPLETE' and prior['count'] == 3 and len(prior['objects']) == 3
                  and all(obj['result'] == 'COMPLETE' for obj in prior['objects']),
                  'Three-cylinder workstation qualification is incomplete')
    lock_dir = ROOT/'logs'/'presentation-multi'
    lock_dir.mkdir(parents=True, exist_ok=True)
    with (lock_dir/'.runner.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if execute_plan:
            source = resume_from or root
            journal = json.loads((source/'status.json').read_text())
            saved = json.loads((source/'layout.json').read_text())
            forecast = json.loads((source/'planning.json').read_text())
            w.require(journal['count']==count and forecast['complete'] and len(forecast['plans'])==count,
                      'Execution requires a complete plan for this demonstration')
            w.require(saved['slots']==slot_metadata, 'Placement slots changed since planning')
            if resume_from:
                first = json.loads((source/'object_01.json').read_text())
                returned = json.loads((source/'restart_return.json').read_text())
                w.require(count==3 and journal['state']=='STOPPED' and len(journal['objects'])==1 and
                          "rcl node's context is invalid" in journal['reason'] and not first['stages']
                          and returned['saved_start_error_rad'] <= .002,
                          'Only the recorded ROS-context failure before the first pickup can be re-admitted')
                root.mkdir()
                pilot.atomic(root/'layout.json', saved)
                pilot.atomic(root/'planning.json', forecast)
                journal.update(state='READMISSION', objects=[], sorting_wall_s=0.,
                               readmission_from=str(source))
                journal.pop('reason', None)
            else:
                w.require(journal['state']=='PLAN_ONLY_PASSED', 'This motion plan has already been used')
            staged = [Object(**dict(item, xyz=tuple(item['xyz']), sizes=tuple(item['sizes'])))
                      for item in saved['objects']]
            w.require(specs[:-count] == staged[:-count], 'Station fixtures changed since planning')
            for expected, actual in zip(specs[-count:], staged[-count:], strict=True):
                w.require(expected.xyz == tuple(actual.xyz) and expected.sizes == tuple(actual.sizes)
                          and expected.color == actual.color and actual.cylinder,
                          'Station pickups changed since planning')
            w.require([item.name for item in staged[-count:]] ==
                      [entry['identity'] for entry in forecast['plans']], 'Identity order changed since planning')
            specs = staged
        else:
            root.mkdir()
            journal = dict(state='SETUP', count=count, objects=[])
            pilot.atomic(root/'layout.json', dict(objects=[vars(item) for item in specs],
                         slots=slot_metadata, reference_markers_m=MARKERS))
        pilot.atomic(root/'status.json', journal)
        watch = pilot.MemoryWatch(root/('execution-memory.jsonl' if execute_plan else 'memory.jsonl'),
                                  lambda: journal['state'], rss_ceiling_mib=512)
        node = None
        try:
            watch.start()
            init_ros()
            node = w.PlanNode()
            node.memory_watch = watch
            guard = verify_runtime(node)
            gz = w.GazeboNode()
            if execute_plan:
                w.require(guard.path.name == journal['guard_session'], 'The checked Gazebo session is no longer active')
                _, poses = check_scene(node, gz, specs, saved_start=bool(resume_from))
                if count == 5:
                    with (qualify_from/'five-attempt.json').open('x') as claim:
                        json.dump(dict(directory=str(root), guard_session=guard.path.name), claim)
                        claim.flush()
                        os.fsync(claim.fileno())
                if not resume_from:
                    journal['state'] = 'RETURN_TO_SAVED_START'
                    pilot.atomic(root/'status.json', journal)
                    restart_recovery.HERE = root
                    restart_recovery.return_prepared_to_start(specs[-count].name, watch, specs, node=node)
                journal['state'] = 'SORTING'
                execute(node, gz, config, specs, samples, slots, root, poses, journal, forecast['plans'])
                journal['state'] = 'COMPLETE'
            else:
                journal['guard_session'] = guard.path.name
                backend = pilot.Backend(node, gz, fresh_readback=True)
                w.require(backend.gazebo_names() == {'robotic_arm','ground_plane'} and
                          not backend.moveit_names(), 'Use a fresh empty guarded world')
                node.destroy_node()
                node = None
                w.rclpy.shutdown()
                live_restore(config, specs, False, sdf_factory=lambda item: make_sdf(item, slots),
                             bin_collision=tray_collision)
                journal['state'] = 'PLAN_ONLY'
                pilot.atomic(root/'status.json', journal)
                init_ros()
                node = w.PlanNode()
                node.memory_watch = watch
                verify_runtime(node)
                plan(node, gz, specs, samples, slots, root)
                journal['state'] = 'PLAN_ONLY_PASSED'
        except BaseException as error:
            journal.update(state='STOPPED', reason=str(error))
            raise
        finally:
            pilot.atomic(root/'status.json', journal)
            if node is not None:
                node.destroy_node()
            if w.rclpy.ok():
                w.rclpy.shutdown()
            watch.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--count', type=int, choices=(3,5), default=3)
    parser.add_argument('--execute-plan', action='store_true')
    parser.add_argument('--qualified-three', type=Path)
    parser.add_argument('--resume-pre-pickup', type=Path)
    args = parser.parse_args()
    if args.resume_pre_pickup and not args.execute_plan:
        parser.error('--resume-pre-pickup requires --execute-plan')
    os.environ.update(OPTIONS)
    run(args.directory.resolve(), args.count, args.qualified_three, args.execute_plan,
        args.resume_pre_pickup)
