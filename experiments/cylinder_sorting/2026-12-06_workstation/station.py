"""Stage, privately plan and qualify the integrated Gazebo workstation."""

import argparse
from contextlib import nullcontext
from collections import deque
from copy import deepcopy
import fcntl
import json
import math
import os
from pathlib import Path
import sys
from threading import Lock
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent/'2026-12-06_presentation_multi_object'))
from demo import (OPTIONS, MultiCycle, check_scene, configure_private, init_ros,
                  live_restore, pilot, restart_recovery, same_pose, verify_runtime, w)
from layout import (PICK, MARKERS, PICKUPS, SLOT_RELEASE, SLOT_SETTLE, Object,
                    bins, build, make_sdf, tray_collision, validate, wall_clearance)
from lift_feedback import LiftFeedback
from carry_feedback import Arm, CarryFeedbackError, CarryWorker, PhysicsAlignment, SimulationClock
from pipeline_feedback import IsolatedTrace
from scene_readback import PersistentSceneReader

FALL_RADIUS = math.sqrt(2)*.010
SETTLED_RADIUS = .010*(1. + math.sin(math.radians(3.)))
PASSIVE_CLEARANCE = .002


def check_staged_scene(node, gz, specs, *, read_gazebo_names=None, read_gazebo_poses=None):
    scene, poses = check_scene(node, gz, specs, read_gazebo_names=read_gazebo_names,
                              read_gazebo_poses=read_gazebo_poses)
    by_id = {obj.id: obj for obj in scene.world.collision_objects}
    for spec in specs:
        kind = w.c.SolidPrimitive.CYLINDER if spec.cylinder else w.c.SolidPrimitive.BOX
        expected = (tray_collision(spec) if spec.floor_z_m is not None else
                    w.c.shape(spec.name, spec.xyz, kind, spec.sizes, spec.yaw))
        observed = by_id[spec.name]
        w.require(observed.header.frame_id=='world' and observed.primitives==expected.primitives
                  and len(observed.primitive_poses)==len(expected.primitive_poses)
                  and all(same_pose(a,b) for a,b in zip(observed.primitive_poses,
                                                       expected.primitive_poses, strict=True)),
                  f'Staged collision geometry changed for {spec.name}')
    return poses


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
    def __init__(self, node, gz, output, config, index, samples, active, specs, snapshot, poses, placement,
                 *, read_gazebo_names=None):
        self.read_gazebo_names = read_gazebo_names
        self.carry_arms = deque(maxlen=128)
        self.carry_arm_lock = Lock()
        self.carry_arm_error = None
        self.physics_carry = os.environ.get('WORKSTATION_CARRY_MONITOR') == 'physics-state'
        fixtures = [item for item in specs if not item.cylinder]
        cylinder_ids = {item.name for item in specs if item.cylinder}

        def make_trace(_transport, fixture_ids, *, cylinder_id):
            joints = (w.p.ARM,w.p.GRIPPER) if self.physics_carry else None
            return IsolatedTrace(cylinder_id,fixture_ids,cylinder_ids,joint_names=joints)

        w.OneCycle.__init__(self, node, gz, output, config, index, cylinder_id=active.name,
                            samples=samples, specs=[*fixtures, active],trace_factory=make_trace)
        self.carry_clock = SimulationClock(self.feedback.node)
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
        self.lift_feedback = None
        self.verified_lift_pose = None

    def arm_state(self, message):
        super().arm_state(message)
        joints = dict(zip(message.joint_names, message.feedback.positions))
        if set(joints) != set(w.p.ARM) or not all(map(math.isfinite, joints.values())):
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec*1e-9
        sample = Arm(stamp, time.monotonic(), tuple(joints[name] for name in w.p.ARM))
        with self.carry_arm_lock:
            if self.carry_arms and stamp < self.carry_arms[-1].sim_s:
                self.carry_arm_error = 'Carry arm simulation timestamps regressed'
            elif stamp > 0 and (not self.carry_arms or stamp > self.carry_arms[-1].sim_s):
                self.carry_arms.append(sample)

    def execute(self, stage, path, scene, **options):
        if stage != 'free-space carry':
            return super().execute(stage, path, scene, **options)
        self.carry_worker = None
        failure = None
        try:
            return super().execute(stage, path, scene, **options)
        except BaseException as error:
            failure = str(error)
            raise
        finally:
            worker = self.carry_worker
            if worker is not None:
                worker.__exit__()
            peak = None if worker is None else 1000*worker.alignment.peak_m
            self.record['maximum_carry_attachment_error_mm'] = peak
            pilot.atomic(self.output.with_suffix('.carry-feedback.json'), dict(
                error=failure, peak_mm=peak, comparisons=[] if worker is None else list(worker.alignment.rows),
                failure_context=None if worker is None else worker.failure_context))

    def carry_sources(self):
        with self.carry_arm_lock:
            if self.carry_arm_error:
                raise CarryFeedbackError(self.carry_arm_error)
            arms = tuple(self.carry_arms)
        poses, static_sim_s = self.trace.snapshot()
        return arms, poses, static_sim_s, self.carry_clock.sample()

    def check_pose_feed(self, seated=False):
        self.trace.check_sources(self.carry_clock.sample()[0])
        return super().check_pose_feed(seated)

    def check_carry_attachment(self, latest):
        if self.carry_worker is None:
            relation, grip = self.carry_watch

            def expected(arm, measured_grip=grip):
                values = dict(zip(w.p.ARM+w.p.GRIPPER, (*arm,*measured_grip), strict=True))
                frames = self.preview.kin.transforms(values)
                return (frames[w.c.held.TOOL_LINK] @ relation)[:3,3]

            alignment = PhysicsAlignment() if self.physics_carry else None
            self.carry_worker = CarryWorker(self.carry_sources,expected,alignment=alignment)
            self.carry_worker.__enter__()
        self.carry_worker.check()

    def close(self):
        try:
            pilot.atomic(self.output.with_suffix('.pose-pipeline.json'), self.trace.evidence())
        finally:
            super().close()

    def observe_controller_result(self, stage, received_s, feedback_sim_s, pose_sim_s):
        if self.lift_feedback is not None:
            self.lift_feedback.controller_result(received_s, feedback_sim_s, pose_sim_s,
                                                 self.feedback.snapshot())

    def lift(self, scene, observed, height, duration, initial):
        suffix = '.first-lift.json' if initial else '.carry-lift.json'
        with LiftFeedback(self.cylinder_id, self.output.with_suffix(suffix)) as observer:
            self.lift_feedback = observer
            try:
                observer.correlate('pre_lift', self.check_pose_feed, expected=observed)
                if initial:
                    observer.capture_in_motion(
                        lambda: self.executing and self.phase=='executing initial 5 mm lift',
                        self.feedback.snapshot)
                current = super().lift(scene, observed, height, duration, initial)
                self.verified_lift_pose = observer.correlate('post_lift', self.check_pose_feed)
                return current
            finally:
                self.lift_feedback = None

    def lift_observation(self):
        pose = self.verified_lift_pose
        self.verified_lift_pose = None
        w.require(pose is not None, 'No timestamped lift observation available')
        return pose

    def validate_release(self, pose):
        self.placement.check_release(w.xyz(pose))

    def validate_settled(self, pose):
        self.placement.check_settled(pose)

    def respawn_next(self):
        poses = super().respawn_next(read_gazebo_names=self.read_gazebo_names)
        self.validate_settled(poses[self.cylinder_id])


def select_slot(active, slots, occupied, key):
    same_color = {slot.key: slot for slot in slots[active.color]}
    w.require(key in same_color and key not in occupied,
              f'Planned slot {key} is occupied or has the wrong colour')
    return Placement(same_color[key], active.name,
                     [xy for used, xy in occupied.items() if used in same_color])


def plan(node, gz, specs, samples, slots, root, *, read_gazebo_names=None, read_gazebo_poses=None):
    scene, poses = check_scene(node, gz, specs, read_gazebo_names=read_gazebo_names,
                                  read_gazebo_poses=read_gazebo_poses)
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
                check_scene(node, gz, specs, poses, read_gazebo_names=read_gazebo_names,
                                  read_gazebo_poses=read_gazebo_poses)
            finally:
                node.private_world = []
        actual, _ = check_scene(node, gz, specs, poses, read_gazebo_names=read_gazebo_names,
                                read_gazebo_poses=read_gazebo_poses)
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


def execute(node, gz, config, specs, samples, slots, root, poses, journal, forecasts, *, read_gazebo_names=None):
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
            scene, boundary = check_scene(node, gz, specs, poses, saved_start=True,
                                          read_gazebo_names=read_gazebo_names)
            cycle = Cycle(node, gz, root/f'object_{i+1:02}.json', config, i, samples,
                          active, specs, scene, boundary, placement, read_gazebo_names=read_gazebo_names)
            cycle.wait_cancel_stationary()
            cycle.wait_pose_boundary()
            cycle.run()
            w.require(cycle.record['complete'], 'Motion protocol incomplete')
            _, poses = check_scene(node, gz, specs, cycle.passive_poses, saved_start=True,
                                   read_gazebo_names=read_gazebo_names)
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


def run(root, count, qualify_from, execute_plan, resume_from=None, resume_staging=None,
        *, read_gazebo_names=None):
    if execute_plan:
        w.require(os.environ.get('WORKSTATION_OBSERVER_SOCKET'),
                  'Workstation motion requires the qualified physics pose observer')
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
        if execute_plan or resume_staging:
            source = resume_from or resume_staging or root
            journal = json.loads((source/'status.json').read_text())
            saved = json.loads((source/'layout.json').read_text())
            w.require(journal['count']==count, 'Cylinder count changed since staging')
            w.require(saved['slots']==slot_metadata, 'Placement slots changed since planning')
            if execute_plan:
                forecast = json.loads((source/'planning.json').read_text())
                w.require(forecast['complete'] and len(forecast['plans'])==count,
                          'Execution requires a complete plan for this demonstration')
            if resume_staging:
                w.require(journal['state']=='STOPPED' and not journal['objects'] and
                          journal['reason'].startswith(('Gazebo world empty did not answer',
                                                        'Gazebo state response was missing')),
                          'Only a Gazebo readback failure before planning qualifies for staging reconciliation')
                root.mkdir()
                pilot.atomic(root/'layout.json', saved)
                journal.update(state='RECONCILE_STAGING', staging_from=str(source))
                journal.pop('reason', None)
            elif resume_from:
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
            if execute_plan:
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
                poses = check_staged_scene(node, gz, specs, read_gazebo_names=read_gazebo_names)
                if resume_from:
                    check_scene(node, gz, specs, poses, saved_start=True, read_gazebo_names=read_gazebo_names)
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
                execute(node, gz, config, specs, samples, slots, root, poses, journal, forecast['plans'],
                        read_gazebo_names=read_gazebo_names)
                journal['state'] = 'COMPLETE'
            else:
                if resume_staging:
                    w.require(journal['guard_session']==guard.path.name,
                              'The Gazebo session from staging is no longer active')
                journal['guard_session'] = guard.path.name
                backend = pilot.Backend(node, gz, fresh_readback=True)
                expected = {'robotic_arm','ground_plane'}
                moveit_names = backend.moveit_names()
                synchronized = False
                if resume_staging:
                    ids = {item.name for item in specs}
                    expected.update(ids)
                    poses = w.read_poses(w.GazeboNode(), ids)
                    for item in specs:
                        w.verify_pose(item.name, poses[item.name], item.xyz, item.yaw)
                    synchronized = moveit_names == ids | {'ground_plane'}
                if read_gazebo_names is None:
                    live_names = backend.gazebo_names()
                else:
                    backend.check()
                    live_names = read_gazebo_names()
                w.require(live_names == expected and (synchronized or not moveit_names),
                          'Gazebo or MoveIt does not match the required staging boundary')
                if not synchronized:
                    node.destroy_node()
                    node = None
                    w.rclpy.shutdown()
                    live_restore(config, specs, False, sdf_factory=lambda item: make_sdf(item, slots),
                                 bin_collision=tray_collision, fresh_readback=True)
                    init_ros()
                    node = w.PlanNode()
                    node.memory_watch = watch
                    verify_runtime(node)
                journal['state'] = 'PLAN_ONLY'
                pilot.atomic(root/'status.json', journal)
                poses = check_staged_scene(node, gz, specs, read_gazebo_names=read_gazebo_names)
                arm_feedback = pilot.FeedbackMonitor(lambda _: None, lambda: 'lift clock preflight',
                                                     root/'preflight-feedback.jsonl')
                try:
                    arm_feedback.wait_initial()
                    with LiftFeedback(specs[-count].name, root/'lift-feedback-preflight.json') as observer:
                        def check_feedback_guard():
                            node.actuator_guard.check()
                            watch.check()

                        observer.correlate('stationary_discovery', check_feedback_guard,
                                           expected=poses[specs[-count].name])
                        observer.correlate('stationary_preflight', check_feedback_guard,
                                           expected=poses[specs[-count].name],
                                           stationary_arm_state=arm_feedback.snapshot)
                finally:
                    arm_feedback.close()
                plan(node, gz, specs, samples, slots, root, read_gazebo_names=read_gazebo_names)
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
    parser.add_argument('--resume-staging', type=Path)
    parser.add_argument('--persistent-scene-reader', action='store_true',
                        help='Reuse an independent Gazebo scene-query process for fresh boundary reads')
    args = parser.parse_args()
    if args.resume_pre_pickup and not args.execute_plan:
        parser.error('--resume-pre-pickup requires --execute-plan')
    if args.resume_staging and args.execute_plan:
        parser.error('--resume-staging runs planning only')
    os.environ.update(OPTIONS)
    with PersistentSceneReader() if args.persistent_scene_reader else nullcontext() as reader:
        run(args.directory.resolve(), args.count, args.qualified_three, args.execute_plan,
            args.resume_pre_pickup, args.resume_staging,
            read_gazebo_names=reader.models if reader is not None else None)
