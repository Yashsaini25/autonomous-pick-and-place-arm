"""Temporary one-cycle wrapper. Requires the successful live drop-test record."""

import argparse
from copy import deepcopy
from dataclasses import replace
from collections import deque
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance, JointTrajectoryControllerState
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.entity_factory_pb2 import EntityFactory
from gz.msgs.entity_pb2 import Entity
from gz.msgs.world_stats_pb2 import WorldStatistics
from gz.transport import Node as GazeboNode
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'experiments/cylinder_sorting/2026-11-29_open_bins'),
                str(ROOT / 'experiments/cylinder_sorting/2026-11-27_plan_only'),
                str(ROOT / 'scripts'), str(ROOT / 'experiments/yaw_sweep')]
import drop_preview as drop
from drop_test import geometry, PoseTrace as BasePoseTrace, quaternion, test_result, xyz
from restore_cylinder_scene import available_memory, objects, sdf, verify_pose, WORLD
from restore_scene import read_poses
from sim_probe import CONTROLLERS, controller_states, gazebo_models
from sorting_layout import CYLINDER_ID, load
from sorting_sampler import SortingSampler
sys.path.insert(0, str(Path(__file__).resolve().parent))
from set_pose_checked import apply as checked_set_pose
from freshness import FeedbackMonitor, run_queue, finite_slow
from gripper_guards import check as check_gripper_tracking
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-03_batch18b'))
from runtime_profile import VELOCITIES, read_profile
from guard_client import attach_active
from identities import IdentityLedger
from instance_reset import InstanceReset
from instance_backend import Backend as InstanceBackend
import planning_diagnostics
import candidate_planner

c, p = drop.c, drop.P
INSTANCE_RESET_READY = True

class PreMotionPathRejected(RuntimeError):
    """A candidate failed validation before any controller goal was sent."""

class PoseTrace(BasePoseTrace):
    """Bound pose history while retaining enough recent data for drop settling."""
    def __init__(self,*args,cylinder_id=CYLINDER_ID,**kwargs):
        self.cylinder_id=cylinder_id
        super().__init__(*args,**kwargs)
        with self.lock:
            self.samples=deque(self.samples,maxlen=5000)

    def observe(self,msg):
        stamp=msg.header.stamp.sec+1e-9*msg.header.stamp.nsec
        with self.lock:
            for pose in msg.pose:
                if pose.name==self.cylinder_id:
                    self.samples.append((stamp,pose));self.latest_wall=time.monotonic()
                if pose.name in self.fixtures:self.fixture_poses[pose.name]=pose


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


class PlanNode(c.PlanNode):
    def timing(self, name, started):
        timings = getattr(self, 'cycle_timings', None)
        if timings is not None:
            values = timings.setdefault(name, {'calls': 0, 'wall_s': 0.})
            values['calls'] += 1
            values['wall_s'] += time.monotonic() - started

    def call(self, service_type, name, request, timeout=8.):
        started = time.monotonic()
        try:
            return super().call(service_type, name, request, timeout=timeout)
        finally:
            self.timing(name, started)

    def action(self, action_type, name, goal, timeout=60.):
        if action_type is not c.MoveGroup or name != '/move_action' or not goal.planning_options.plan_only:
            raise RuntimeError('Only private MoveGroup plan-only actions are permitted')
        goal.request.max_velocity_scaling_factor = .30
        goal.request.max_acceleration_scaling_factor = .60
        diff=goal.planning_options.planning_scene_diff
        additions={o.id for o in diff.world.collision_objects}
        diff.world.collision_objects=([deepcopy(o) for o in self.private_world if o.id not in additions]
                                      + list(diff.world.collision_objects))
        watch=getattr(self,'memory_watch',None)
        guard=getattr(self,'actuator_guard',None)
        if watch:watch.check()
        if guard:guard.check()
        started=time.monotonic()
        client=ActionClient(self,action_type,name);handle=None;result=None
        try:
            require(client.wait_for_server(timeout_sec=5.),f'Action unavailable: {name}')
            sent=client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self,sent,timeout_sec=8.)
            require(sent.done() and sent.result() is not None,'Planning goal acknowledgement unknown; holding still')
            handle=sent.result();require(handle.accepted,'Planning goal rejected')
            result=handle.get_result_async();deadline=time.monotonic()+timeout
            while not result.done():
                if watch:watch.check()
                if guard:guard.check()
                require(time.monotonic()<deadline,'Planning request timed out')
                rclpy.spin_once(self,timeout_sec=.1)
            if watch:watch.check()
            if guard:guard.check()
            response=result.result()
            require(response is not None,'Planning result unavailable')
            require(not response.result.executed_trajectory.joint_trajectory.points,
                    'Unexpected executed trajectory in plan-only result')
            return response
        except BaseException:
            if handle is not None and handle.accepted and result is not None and not result.done():
                cancel=handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self,cancel,timeout_sec=4.)
                if not cancel.done() or not cancel.result().goals_canceling:
                    raise RuntimeError('Planning cancellation not acknowledged; hold still')
                rclpy.spin_until_future_complete(self,result,timeout_sec=4.)
                if not result.done():
                    raise RuntimeError('Planning cancellation did not finish; hold still')
            raise
        finally:
            client.destroy()
            self.timing(name, started)


def measured_pose(proto):
    result = c.Pose()
    result.position.x, result.position.y, result.position.z = xyz(proto)
    result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = quaternion(proto)
    return result


def time_free_space(path):
    """Preserve the path and apply the configured velocity/acceleration limits."""
    scale = 1.
    for _ in range(20):
        candidate = deepcopy(path)
        for point in candidate.points:
            time_ns = round(p.time_seconds(point)*scale*1e9)
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(time_ns, 10**9)
            point.velocities = [v/scale for v in point.velocities]
            point.accelerations = [a/scale**2 for a in point.accelerations]
        candidate.points[-1].velocities = [0.]*len(candidate.points[-1].velocities)
        try:
            p.replay(candidate, lambda q: None, .15, .60)
        except RuntimeError as error:
            if str(error) != 'Timed path exceeds checked velocity or acceleration limits':
                raise
            scale *= 1.1
        else:
            return candidate
    raise RuntimeError('Could not retime the free-space trajectory within 0.30/0.60 scaling.')


def scaled_timing(path, velocity, acceleration, requested=1.):
    """Uniformly retime the same interpolated curve, with margin for timestamp rounding."""
    peak_velocity, peak_acceleration = p.motion_peaks(path)
    scale = max(requested, 1.001*peak_velocity/velocity, math.sqrt(1.001*peak_acceleration/acceleration))
    candidate = deepcopy(path)
    for point in candidate.points:
        time_ns = round(p.time_seconds(point)*scale*1e9)
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(time_ns, 10**9)
        point.velocities = [v/scale for v in point.velocities]
        point.accelerations = [a/scale**2 for a in point.accelerations]
    peaks = p.motion_peaks(candidate)
    require(peaks[0] <= velocity and peaks[1] <= acceleration,
            'Interpolated trajectory exceeds its motion limits after retiming.')
    return candidate, scale, peaks


LIFT_DURATIONS = {'reference': (8., 18.), 'half': (4., 9.), 'quarter': (2., 4.5)}


class OneCycle:
    def __init__(self, node, gz, output, config, sample_index=0, reset_to_same_sample=False, cylinder_id=CYLINDER_ID, recovery_preclosed=False, *, samples=None, specs=None, trace_factory=PoseTrace):
        self.node, self.gz, self.output = node, gz, output
        setup_started = time.monotonic()
        active_profile = read_profile(node)
        if active_profile == 'provisional_actuators':
            if getattr(node, 'actuator_guard', None) is None:
                node.actuator_guard=attach_active(ROOT,active_profile)
            require(getattr(node, 'actuator_guard', None) is not None,
                    'Provisional actuator execution requires an independent safety guard.')
            node.actuator_guard_required = True
            node.actuator_guard.check()
        self.cylinder_id = cylinder_id
        self.sample_index = sample_index
        self.reset_to_same_sample = reset_to_same_sample
        if samples is None:
            self.sampler = SortingSampler(config['baskets'])
            for _ in range(sample_index):
                self.sampler.draw()
            first = self.sampler.draw()
            self.next_pick = first if reset_to_same_sample else self.sampler.draw()
        else:
            first = samples[sample_index]
            following = min(sample_index + 1, len(samples) - 1)
            self.next_pick = first if reset_to_same_sample else samples[following]
        self.specs = list(specs) if specs is not None else objects(config,first.x,first.y,first.color)
        self.specs[-1] = replace(self.specs[-1],name=cylinder_id)
        self.pick = self.specs[-1]
        self.destination = next(spec for spec in self.specs
                                if spec.floor_z_m is not None and spec.color == self.pick.color)
        require(first.basket is not None and self.next_pick.basket is not None,
                'The first two sample colors need verified bins.')
        preview_started = time.monotonic()
        planning_distances = os.environ.get('SORTING_PLANNING_DISTANCES', '1') != '0'
        require(planning_distances or active_profile == 'provisional_actuators',
                'Experimental planning diagnostics require the guarded provisional profile.')
        self.preview = drop.Preview(node, cylinder_id=cylinder_id, distance=planning_distances)
        preview_wall = time.monotonic() - preview_started
        scene = node.scene()
        self.fixture_ids = {spec.name for spec in self.specs if not spec.cylinder}
        names = self.fixture_ids | {self.cylinder_id}
        self.fixtures = [obj for obj in scene.world.collision_objects if obj.id in self.fixture_ids
                         and obj.id != c.TABLE]
        self.models = read_poses(gz, names)
        require(not scene.robot_state.attached_collision_objects, 'MoveIt already has an attached object.')
        self.controls = controller_states(node)
        require(all(self.controls.get(name) == 'active' for name in CONTROLLERS), 'A controller is inactive.')
        arm, grip = self.joints(scene)
        require(max(abs(arm - c.reset.INITIAL)) <= .002 and
                (max(abs(grip)) <= .002 or
                 (recovery_preclosed and max(abs(grip - np.array([self.preview.jaw(1.-.025/1.14)[n] for n in p.GRIPPER]))) <= .002)),
                'The saved-start and open or verified pre-close gripper tolerances must pass.')
        world_objects = {obj.id:obj for obj in scene.world.collision_objects}
        for obj in self.specs:
            verify_pose(obj.name, self.models[obj.name], obj.xyz, obj.yaw)
            verify_pose(obj.name, world_objects[obj.name].pose, obj.xyz, obj.yaw)
        self.fixed = {name: self.models[name] for name in self.fixture_ids}
        self.trace = trace_factory(gz, self.fixture_ids, cylinder_id=cylinder_id)
        self.record = dict(stages=[], tracking_trips=[], complete=False, speed_scaling=[.30,.60])
        self.arm_hold = None
        self.feedback_error = None
        self.arm_latest = None
        self.carry_watch = None
        self.held_xy_guard = None
        self.held_gripper_target = None
        self.executing=False
        self.phase='initializing'
        self.feedback=FeedbackMonitor(self.arm_state,lambda:self.phase,
                                      self.output.with_name('stale_feedback.jsonl'))
        self.feedback.wait_initial()
        self.record['profile_setup_wall_s'] = time.monotonic() - setup_started
        self.record['preview_construction_wall_s'] = preview_wall
        self.lift_timing = os.environ.get('SORTING_LIFT_TIMING','reference')
        self.descent_scale = float(os.environ.get('SORTING_DESCENT_SCALE','1'))
        self.free_acceleration = float(os.environ.get('SORTING_FREE_ACCELERATION','0.6'))
        self.free_scale = float(os.environ.get('SORTING_FREE_SCALE','1'))
        self.carry_scale = float(os.environ.get('SORTING_CARRY_SCALE',str(self.free_scale)))
        self.return_scale = float(os.environ.get('SORTING_RETURN_SCALE',str(self.free_scale)))
        scales = (self.free_scale, self.carry_scale, self.return_scale)
        require(self.lift_timing in LIFT_DURATIONS and self.descent_scale in (.75, 1.)
                and self.free_acceleration in (.4, .6) and all(scale in (.85, 1.) for scale in scales),
                'Invalid performance timing selection.')
        require(active_profile == 'provisional_actuators' or
                (self.lift_timing == 'reference' and self.descent_scale == 1.
                 and scales == (1., 1., 1.) and self.free_acceleration == .6),
                'Experimental trajectory timing requires the guarded provisional profile.')
        self.record['performance_profile'] = getattr(node,'performance_profile','reference')
        self.record['lift_timing'] = self.lift_timing
        self.record['descent_scale'] = self.descent_scale
        self.record['free_space_timing'] = dict(acceleration_rad_s2=self.free_acceleration,
                                                other=self.free_scale, carry=self.carry_scale,
                                                return_scale=self.return_scale)
        self.prepared = {} if os.environ.get('SORTING_PREPARED_CARRY', '0') == '1' else None
        self.record['planning_collision_distance_diagnostics'] = planning_distances
        self.record['prepared_carry_enabled'] = self.prepared is not None
        self.execution_distances = os.environ.get('SORTING_EXECUTION_DISTANCES','1') != '0'
        self.record['execution_collision_distance_diagnostics'] = self.execution_distances

    def close(self):
        self.trace.close()
        self.feedback.close()

    def save(self):
        temporary=self.output.with_suffix(self.output.suffix+'.tmp')
        with temporary.open('w') as stream:
            json.dump(self.record,stream,indent=2,allow_nan=False)
            stream.write('\n');stream.flush();os.fsync(stream.fileno())
        os.replace(temporary,self.output)

    def event(self, data):
        data.update(wall_unix_s=time.time(),wall_monotonic_s=time.monotonic(),phase=self.phase)
        with self.output.with_suffix('.trace.jsonl').open('a', buffering=1) as stream:
            stream.write(json.dumps(data,allow_nan=False)+'\n')

    def wait_cancel_stationary(self, timeout=10.):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            data=self.feedback.snapshot();now=time.monotonic()
            if (now-data.get('arm_stamp',0)<=1. and now-data.get('joint_stamp',0)<=1.
                    and all(finite_slow(data.get(k)) for k in
                            ('joint_velocity','command_velocity','measured_velocity'))):
                return
            rclpy.spin_once(self.node,timeout_sec=.05)
        raise RuntimeError('Cancellation completed but fresh stationary arm state is unconfirmed; hold still')

    @staticmethod
    def joints(scene):
        values = p.joint_values(scene.robot_state)
        return (np.array([values[n] for n in p.ARM]), np.array([values[n] for n in p.GRIPPER]))

    def arm_state(self, message):
        if set(message.joint_names) != set(p.ARM) or len(message.feedback.positions) != len(p.ARM):
            return
        values = dict(zip(message.joint_names, message.feedback.positions, strict=True))
        self.arm_latest = time.monotonic(), np.array([values[n] for n in p.ARM])
        if self.arm_hold is not None and max(abs(self.arm_latest[1]-self.arm_hold)) > .02:
            self.feedback_error = 'Arm moved more than 0.02 rad during a gripper stage.'
        if abs(self.arm_latest[1][0]) >= 1.5708-math.radians(1.):
            self.feedback_error = 'Joint 1 reached within 1 degree of its URDF limit.'

    def check_pose_feed(self, seated=False):
        guard=getattr(self.node,'actuator_guard',None)
        if getattr(self.node,'actuator_guard_required',False):
            require(guard is not None, 'Required independent actuator guard is unavailable.')
        if guard is not None:guard.check()
        if getattr(self.node,'memory_watch',None) is not None:
            self.node.memory_watch.check()
        available_memory()
        wait=self.feedback.ensure(self.executing,self.phase)
        if wait['waited']:
            self.record.setdefault('stationary_feedback_waits',[]).append({'phase':self.phase,**wait})
            self.save()
        self.feedback.log_other_stale(self.phase)
        if self.held_gripper_target is not None:
            data=self.feedback.snapshot()
            require(time.monotonic()-data.get('gripper_stamp',0.)<=1.,'Lost fresh held-gripper feedback.')
            vals=dict(zip(data.get('gripper_names',[]),data.get('gripper_positions',[])))
            require(all(n in vals for n in p.GRIPPER),'Incomplete held-gripper feedback.')
            err=max(abs(vals[n]-self.held_gripper_target[i]) for i,n in enumerate(p.GRIPPER))
            require(err<=.01,f'Held gripper exceeded 0.01 rad error ({err:.6f}).')
        with self.trace.lock:
            latest = self.trace.samples[-1] if self.trace.samples else None
            fresh = self.trace.latest_wall
            fixture_poses = self.trace.fixture_poses.copy()
        if latest is None or time.monotonic()-fresh>1.:
            self.feedback.record({'event':'stale_object_sample',
                                  'age_s':None if not fresh else time.monotonic()-fresh,
                                  'phase':self.phase,'moving':self.executing,'cpu_run_queue':run_queue()})
            raise RuntimeError('Lost Gazebo cylinder feedback.')
        for name, original in self.fixed.items():
            require(name in fixture_poses, f'Lost Gazebo feedback for {name}.')
            seen = fixture_poses[name]
            angle = 2*math.acos(min(1., abs(np.dot(quaternion(seen), quaternion(original)))))
            require(math.dist(xyz(seen), xyz(original)) <= .0001 and angle <= .002, f'{name} moved.')
        if seated:
            require(math.dist(xyz(latest[1]), xyz(self.models[self.cylinder_id])) <= .0001,
                    'The cylinder moved before closure.')
        if getattr(self,'held_xy_guard',None) is not None:
            drift=math.dist(xyz(latest[1])[:2],self.held_xy_guard[:2])
            self.record['held_xy_drift_from_closure_end_mm']=1000*drift
            require(drift<=.0005,'Held cylinder moved more than 0.5 mm in XY from closure end.')
        if getattr(self,'carry_watch',None) is not None:
            self.check_carry_attachment(latest)
        require(self.feedback_error is None, self.feedback_error)
        return latest

    def check_carry_attachment(self, latest):
        require(self.arm_latest is not None and time.monotonic()-self.arm_latest[0] <= 1.,
                'Lost arm feedback while checking carried cylinder.')
        relation,grip=self.carry_watch
        values=dict(zip(p.ARM+p.GRIPPER,(*self.arm_latest[1],*grip),strict=True))
        frames=self.preview.kin.transforms(values)
        expected=(frames[c.held.TOOL_LINK] @ relation)[:3,3]
        displacement=float(np.linalg.norm(np.asarray(xyz(latest[1]))-expected))
        self.record['maximum_carry_attachment_error_mm']=max(
            self.record.get('maximum_carry_attachment_error_mm',0.),1000*displacement)
        require(displacement<=.004,'Cylinder departed the monitored attachment by more than 4 mm during carry.')

    def gap(self, arm, grip, grasp_axis):
        frames = self.preview.kin.transforms(dict(zip(p.ARM+p.GRIPPER, (*arm,*grip), strict=True)))
        spans = []
        for name, frame, half in self.preview.geometry.pads:
            transform = frames[name] @ frame
            center = float(transform[:3, 3] @ grasp_axis)
            extent = abs(transform[:3, :3].T @ grasp_axis) @ half
            spans.append((center-extent, center+extent))
        spans.sort()
        return float(spans[1][0]-spans[0][1])

    def measured_gap(self, arm, grip):
        frames=self.preview.kin.transforms(dict(zip(p.ARM+p.GRIPPER,(*arm,*grip),strict=True)))
        centers=[(frames[name] @ frame)[:3,3] for name,frame,_ in self.preview.geometry.pads]
        axis=centers[1]-centers[0]
        require(np.linalg.norm(axis)>1e-9,'Cannot determine jaw gap axis')
        return self.gap(arm,grip,axis/np.linalg.norm(axis))

    def check_stabilization_collision(self, scene, arm, grip, pose):
        """Check the measured cylinder, allowing only intended finger contact."""
        q = quaternion(pose)
        require(all(math.isfinite(v) for v in q) and abs(sum(v*v for v in q)-1.) < 1e-6,
                'Invalid cylinder orientation during stabilization.')
        tilt = math.acos(max(-1., min(1., 1.-2.*(q[0]*q[0]+q[1]*q[1]))))
        require(tilt <= .002, 'Cylinder orientation left validated upright geometry during stabilization.')
        measured = deepcopy(scene)
        cylinder = next(o for o in measured.world.collision_objects if o.id == self.cylinder_id)
        cylinder.pose = measured_pose(pose)
        check = drop.ContactCheck(p.local_scene(measured, self.preview.model))
        for finger in ('finger_1','finger_2'):
            check.local.allowed_collision_matrix.set_entry(finger,self.cylinder_id,True)
        check(p.state_at(measured.robot_state,arm,dict(zip(p.GRIPPER,grip,strict=True))))

    def closure_endpoint(self, target, grasp_axis, progress, timeout=2.):
        """Check a closed-on-cylinder grasp using gap, XY, and joint errors."""
        started=time.monotonic(); sim_start=None; recent=[]
        baseline=self.models[self.cylinder_id]
        original_arm,initial_grip=self.joints(self.node.scene())
        self.arm_hold=original_arm
        progress.setdefault('closure_samples',[])
        progress['endpoint_errors_rad']=(np.asarray(initial_grip)-np.asarray(target)).tolist()
        self.save()
        try:
            while True:
                spin_end=time.monotonic()+.1
                while time.monotonic()<spin_end:
                    rclpy.spin_once(self.node,timeout_sec=min(.02,max(0.,spin_end-time.monotonic())))
                    self.check_pose_feed()
                stamp,pose=self.check_pose_feed()
                if sim_start is None:sim_start=stamp
                require(time.monotonic()-started<=10.,'Grasp stabilization wall watchdog expired.')
                feedback=self.feedback.snapshot()
                require(time.monotonic()-feedback.get('gripper_stamp',0.)<=1.,'Stale gripper feedback during stabilization.')
                scene=self.node.scene();arm,_=self.joints(scene)
                measured=dict(zip(feedback.get('gripper_names',[]),feedback.get('gripper_positions',[])))
                require(all(n in measured for n in p.GRIPPER),'Incomplete gripper feedback during stabilization.')
                grip=np.array([measured[n] for n in p.GRIPPER])
                errors=np.asarray(grip)-np.asarray(target)
                gap=self.gap(arm,grip,grasp_axis)
                xy=math.dist(xyz(pose)[:2],xyz(baseline)[:2])
                now=time.monotonic()
                sample={'elapsed_s':now-started,'joint_errors_rad':errors.tolist(),
                        'gap_mm':1000*gap,'cylinder_xy_displacement_mm':1000*xy}
                progress['closure_samples'].append(sample)
                progress['endpoint_errors_rad']=sample['joint_errors_rad']
                self.save()
                require(xy<.0005,'Cylinder moved 0.5 mm or more in XY during closure.')
                require(abs(pose.position.z-baseline.position.z)<=.0005,'Cylinder not seated during grasp stabilization.')
                self.check_stabilization_collision(scene,arm,grip,pose)
                gaps=self.preview.geometry.gaps(arm,dict(zip(p.GRIPPER,grip,strict=True)),xyz(pose))
                require(min(gaps)>=-.001,'Unexpected finger-cylinder penetration during stabilization.')
                valid=(max(abs(errors))<=.01 and .0195<=gap<=.0206 and max(gaps)<=.0002)
                if not valid:recent=[]
                else:recent.append((stamp,gap))
                recent=[r for r in recent if r[0]>=stamp-.7]
                if (recent and stamp-recent[0][0]>=.5 and .0195<=gap<=.0206
                        and max(v for _,v in recent)-min(v for _,v in recent)<=.00005
                        and all(.0195<=v<=.0206 for _,v in recent)):
                    progress.update(closure_gap_mm=1000*gap,closure_settling_time_s=now-started,
                                    closure_xy_displacement_mm=1000*xy,success=True)
                    self.held_gripper_target=np.asarray(target)
                    self.save();return scene
                if stamp-sim_start>=timeout:
                    raise RuntimeError('Grasp did not stabilize within 2 s simulation time.')
        finally:
            self.arm_hold=None
            self.save()

    def execute(self, stage, path, scene, *, collision=None, arm_cap=False,
                closing_axis=None, seated=False, free=False):
        validation_started = time.monotonic()
        self.phase='validating '+stage
        self.event({'event':'phase_start','stage':stage})
        arm, grip = self.joints(scene)
        arm_motion = path.joint_names == p.ARM
        start = arm if arm_motion else grip
        progress = dict(stage=stage, peak_rad=0., feedback_samples=0,
                        endpoint_target_rad=list(path.points[-1].positions),
                        endpoint_joint_names=list(path.joint_names), endpoint_samples=[])
        self.record['stages'].append(progress)
        self.save()
        try:
            performance = getattr(self.node,'performance_profile','reference')
            velocity, acceleration = (.15, .60) if free else (.50, 1.)
            sample_period = .02
            if free:
                acceleration = getattr(self,'free_acceleration',.60)
                requested = getattr(self,'free_scale',1.)
                if stage == 'free-space carry':
                    requested = getattr(self,'carry_scale',requested)
                elif 'return' in stage:
                    requested = getattr(self,'return_scale',requested)
                if performance != 'reference':
                    velocity = .30 * VELOCITIES[performance]
                    requested *= .1
                    # Preserve the endpoint-stop behavior of the reference retimer.
                    path = deepcopy(path)
                    path.points[-1].velocities = [0.] * len(path.points[-1].velocities)
                else:
                    path = time_free_space(path)
                if requested != 1. or acceleration != .60:
                    path, scale, peaks = scaled_timing(path, velocity, acceleration, requested)
                    sample_period *= min(1., scale)
                    progress['commanded_peak_velocity_rad_s'], progress['commanded_peak_acceleration_rad_s2'] = peaks
            elif arm_motion and (stage == '40 mm pickup descent' or 'lift' in stage):
                requested = getattr(self,'descent_scale',1.) if stage == '40 mm pickup descent' else 1.
                if requested != 1. or getattr(self,'lift_timing','reference') != 'reference':
                    if 'lift' in stage:
                        # Match the original pickup planner's contact-phase motion limits.
                        velocity, acceleration = .07, .25
                    path, scale, peaks = scaled_timing(path, velocity, acceleration, requested)
                    sample_period *= min(1., scale)
                    if 'lift' in stage:
                        original = LIFT_DURATIONS['reference'][stage == 'extra 20 mm lift']
                        sample_period *= min(1., p.time_seconds(path.points[-1]) / original)
                    progress['commanded_peak_velocity_rad_s'], progress['commanded_peak_acceleration_rad_s2'] = peaks
            require(arm_motion or path.joint_names == p.GRIPPER, 'Unexpected trajectory joint list.')
            require(max(abs(start-path.points[0].positions)) <= .002, f'{stage} is off the checked start.')
            if collision is None:
                checker = drop.ContactCheck(p.local_scene(scene, self.preview.model),
                                            distance=getattr(self,'execution_distances',True))
                collision = checker
            def inspect(q):
                if arm_motion:
                    require(abs(q[0]) < 1.5708-math.radians(1.), f'{stage} approaches joint 1 limit within 1 degree.')
                    require(not arm_cap or q[1] <= math.radians(42.)+1e-7, f'{stage} exceeds the pickup cap.')
                    collision(p.state_at(scene.robot_state,q))
                else:
                    collision(p.state_at(scene.robot_state, arm, dict(zip(p.GRIPPER,q,strict=True))))
            for q in np.linspace(start, path.points[0].positions, 7):
                inspect(q)
            if sample_period == .02:
                p.replay(path, inspect, velocity, acceleration)
            else:
                p.replay(path, inspect, velocity, acceleration, sample_period)
            self.check_pose_feed(seated)
            progress['validation_wall_s'] = time.monotonic() - validation_started
            progress['commanded_duration_s'] = p.time_seconds(path.points[-1])
        except BaseException as error:
            target=np.asarray(path.points[-1].positions)
            progress['endpoint_errors_rad']=(start-target).tolist()
            if arm_motion:
                progress['endpoint_tool_error_mm']=float(1000*np.linalg.norm(
                    self.preview.kin.fk(start)[0]-self.preview.kin.fk(target)[0]))
            progress['validation_failure']=str(error)
            self.save()
            if stage == 'free-space pregrasp' and isinstance(error,c.Rejected):
                raise PreMotionPathRejected(str(error)) from error
            raise
        arm_controller = 'arm_controller' if arm_motion else 'gripper_controller'
        client = ActionClient(self.node, FollowJointTrajectory, f'/{arm_controller}/follow_joint_trajectory')
        goal = FollowJointTrajectory.Goal(trajectory=path)
        goal.path_tolerance = [JointTolerance(name=name, position=.02 if arm_motion else .06)
                               for name in path.joint_names]
        print(f'Executing {stage}', flush=True)
        self.save()
        last = time.monotonic()
        start_pose = self.check_pose_feed(seated)[1]
        self.arm_hold = None if arm_motion else arm
        self.feedback_error = None

        controller_feedback_sim_s = None

        def receive(message):
            nonlocal last, controller_feedback_sim_s
            values = message.feedback
            last = time.monotonic()
            controller_feedback_sim_s = values.header.stamp.sec + 1e-9*values.header.stamp.nanosec
            progress['feedback_samples'] += 1
            if values.joint_names != path.joint_names or not all(
                    len(seq) == len(path.joint_names) and all(map(math.isfinite, seq))
                    for seq in (values.error.positions, values.actual.positions)):
                self.feedback_error = f'{stage} has invalid feedback.'
                return
            peak = max(abs(e) for e in values.error.positions)
            progress['peak_rad'] = max(progress['peak_rad'], peak)
            speeds = values.actual.velocities
            if len(speeds) == len(path.joint_names) and all(map(math.isfinite, speeds)):
                progress['measured_peak_velocity_rad_s'] = max(
                    progress.get('measured_peak_velocity_rad_s', 0.), max(map(abs, speeds)))
            limit = .02 if arm_motion else .06
            try:
                stamp, current_pose = self.check_pose_feed()
                axis=getattr(self,'grasp_axis',None)
                if axis is None:
                    jaw_gap=None
                elif arm_motion:
                    data=self.feedback.snapshot()
                    require(time.monotonic()-data.get('gripper_stamp',0.)<=1.,
                            'Stale gripper feedback while recording jaw gap')
                    measured=dict(zip(data.get('gripper_names',[]),data.get('gripper_positions',[])))
                    require(all(name in measured for name in p.GRIPPER),'Incomplete gripper feedback')
                    jaw_gap=1000*self.measured_gap(values.actual.positions,[measured[name] for name in p.GRIPPER])
                else:
                    require(self.arm_latest and time.monotonic()-self.arm_latest[0]<=1.,
                            'Stale arm feedback while recording jaw gap')
                    jaw_gap=1000*self.measured_gap(self.arm_latest[1],values.actual.positions)
                self.event({'event':'controller_feedback','stage':stage,'sim_stamp':stamp,
                            'controller_sim_stamp':controller_feedback_sim_s,
                            'joint_names':list(values.joint_names),
                            'commanded_rad':list(values.desired.positions),
                            'actual_rad':list(values.actual.positions),
                            'errors_rad':list(values.error.positions),
                            'jaw_gap_mm':jaw_gap,
                            'cylinder_xyz_m':xyz(current_pose),
                            'cylinder_quaternion':quaternion(current_pose)})
            except Exception as error:
                self.feedback_error=str(error)
                return
            if closing_axis is not None:
                try:
                    stamp, pose = self.check_pose_feed()
                    if not self.arm_latest or time.monotonic()-self.arm_latest[0] > 1.:
                        raise RuntimeError('Lost arm feedback while monitoring the gripper switch.')
                    gap = self.gap(self.arm_latest[1], values.actual.positions, closing_axis)
                    if math.dist(xyz(pose)[:2],xyz(self.models[self.cylinder_id])[:2])>.0005:
                        raise RuntimeError('Cylinder moved 0.5 mm or more in XY during closure.')
                    moved = math.dist(xyz(pose), xyz(start_pose)) >= .000001
                    if moved and 'first_cylinder_movement' not in progress:
                        progress['first_cylinder_movement']={'gap_mm':1000*gap,'sim_stamp':stamp}
                    if 'switch' not in progress and gap <= .023:
                        progress['switch'] = dict(gap_mm=1000*gap, sim_stamp=stamp,
                                                  reason='23 mm jaw gap')
                    gaps=self.preview.geometry.gaps(self.arm_latest[1],dict(zip(p.GRIPPER,values.actual.positions,strict=True)),xyz(pose))
                    if min(gaps)<-.001 or (min(gaps)<=0. and max(gaps)>.0002):
                        raise RuntimeError('Unexpected finger-cylinder penetration during closure.')
                    collision(p.state_at(scene.robot_state,self.arm_latest[1],dict(zip(p.GRIPPER,values.actual.positions,strict=True))))
                    self.event({'event':'closure_geometry','sim_stamp':stamp,'gap_mm':1000*gap,
                        'finger_gaps_mm':[1000*g for g in gaps],
                        'actual_rad':list(values.actual.positions),'errors_rad':list(values.error.positions),
                        'commanded_rad':list(values.desired.positions),
                        'cylinder_xyz_m':xyz(pose),'cylinder_quaternion':quaternion(pose)})
                    progress['contact_evidence']='modeled geometry only; physical contact not measured'
                except Exception as error:
                    self.feedback_error = str(error)
                    return
            if arm_motion:
                if peak > limit:
                    self.feedback_error = f'{stage} exceeded {limit:.2f} rad tracking error ({peak:.6f} rad).'
            else:
                try:
                    check_gripper_tracking(values.error.positions,values.actual.positions,start,contact=False)
                except RuntimeError as error:
                    self.feedback_error=f'{stage}: {error}'

        handle = result = None
        execution_started = time.monotonic()
        execution_sim_start = None
        try:
            require(client.wait_for_server(timeout_sec=4.), f'{arm_controller} is unavailable.')
            execution_sim_start,latest_pose=self.check_pose_feed(seated)
            if stage=='initial 5 mm lift' and getattr(self,'held_xy_guard',None) is not None:
                self.record['immediate_pre_lift_readback']={
                    'xyz_m':xyz(latest_pose),
                    'xy_drift_from_closure_end_mm':1000*math.dist(xyz(latest_pose)[:2],self.held_xy_guard[:2])}
                self.models[self.cylinder_id]=deepcopy(latest_pose)
                self.held_xy_guard=None
                self.save()
            self.phase='executing '+stage
            self.executing=True
            guard=getattr(self.node,'actuator_guard',None)
            if guard is not None:
                sent = guard.submit(self.node, client, goal, receive)
            else:
                sent = client.send_goal_async(goal, feedback_callback=receive)
                rclpy.spin_until_future_complete(self.node, sent, timeout_sec=5.)
            require(sent.done() and sent.result() is not None, f'{stage} goal acknowledgement is unknown.')
            handle = sent.result()
            require(handle.accepted, f'{stage} goal was rejected.')
            result = handle.get_result_async()
            last = time.monotonic()
            deadline = last + max(30., 12*p.time_seconds(path.points[-1]))
            while not result.done():
                rclpy.spin_once(self.node, timeout_sec=.02)
                self.check_pose_feed(seated)
                require(time.monotonic()-last <= 1. and time.monotonic() < deadline,
                        f'{stage} lost feedback or timed out.')
            result_monotonic = time.monotonic()
            execution_sim_end, _ = self.check_pose_feed(seated)
            if math.isfinite(execution_sim_end) and execution_sim_end > execution_sim_start:
                progress['execution_sim_s'] = execution_sim_end - execution_sim_start
            else:
                progress['execution_sim_timing_unavailable'] = 'Pose clock did not advance'
            response = result.result()
            require(response.status == GoalStatus.STATUS_SUCCEEDED and response.result.error_code == 0
                    and progress['feedback_samples'] > 0, f'{stage} reported a controller error.')
            self.observe_controller_result(stage, result_monotonic, controller_feedback_sim_s,
                                           execution_sim_end)
            if closing_axis is not None:
                require('switch' in progress, 'Closure completed without a measured 23 mm monitor switch.')
            print(f'{stage} controller completed with {progress["peak_rad"]:.6f} rad peak tracking error.', flush=True)
        except BaseException as error:
            if handle is not None and handle.accepted and result is not None and not result.done():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=4.)
                progress['cancel_confirmed'] = cancel.done() and bool(cancel.result().goals_canceling)
                if not progress['cancel_confirmed']:
                    self.record['tracking_trips'].append(str(error))
                    raise RuntimeError(f'{stage} cancellation not acknowledged; hold still') from error
                rclpy.spin_until_future_complete(self.node,result,timeout_sec=4.)
                if not result.done():
                    raise RuntimeError(f'{stage} cancellation did not reach a terminal result; hold still') from error
                self.wait_cancel_stationary()
            try:
                final = self.joints(self.node.scene())[0 if arm_motion else 1]
                target = np.asarray(path.points[-1].positions)
                progress['endpoint_errors_rad'] = (final-target).tolist()
                if arm_motion:
                    progress['endpoint_tool_error_mm'] = float(1000*np.linalg.norm(
                        self.preview.kin.fk(final)[0]-self.preview.kin.fk(target)[0]))
            except Exception as diagnostic_error:
                progress['endpoint_readback_error'] = str(diagnostic_error)
            self.record['tracking_trips'].append(str(error))
            raise
        finally:
            progress['execution_wall_s'] = time.monotonic() - execution_started
            if 'execution_sim_s' in progress and progress['execution_wall_s'] > 0:
                progress['execution_real_time_factor'] = progress['execution_sim_s'] / progress['execution_wall_s']
            self.executing=False
            self.phase='settling '+stage
            self.event({'event':'controller_end','stage':stage})
            self.arm_hold = None
            client.destroy()
            self.save()
        target = np.asarray(path.points[-1].positions)
        if closing_axis is not None:
            progress['controller_success']=True
            self.closure_completed_monotonic=time.monotonic()
            return self.closure_endpoint(target,closing_axis,progress)
        started = time.monotonic()
        stable_since = None
        timeout = 5. if (free and arm_motion) or not arm_motion else 0.
        if not arm_motion:
            self.arm_hold=arm
        try:
            while True:
                if timeout:
                    # Spin for fresh feedback and enforce the existing monitors
                    # throughout the settling interval.
                    spin_end = min(time.monotonic()+.1, started+timeout)
                    while time.monotonic() < spin_end:
                        rclpy.spin_once(self.node, timeout_sec=min(.02, max(0.,spin_end-time.monotonic())))
                        self.check_pose_feed(seated)
                    require(self.arm_latest is not None and time.monotonic()-self.arm_latest[0] <= 1.,
                            f'{stage} lost arm feedback during settling.')
                    final = self.arm_latest[1] if arm_motion else self.joints(self.node.scene())[1]
                else:
                    final = self.joints(self.node.scene())[0 if arm_motion else 1]
                now = time.monotonic()
                errors = np.asarray(final)-target
                sample = {'elapsed_s':now-started, 'errors_rad':errors.tolist(),
                          'max_error_rad':float(max(abs(errors)))}
                if arm_motion:
                    sample['tool_position_error_mm'] = float(1000*np.linalg.norm(
                        self.preview.kin.fk(final)[0]-self.preview.kin.fk(target)[0]))
                progress['endpoint_samples'].append(sample)
                progress['endpoint_errors_rad'] = sample['errors_rad']
                progress['endpoint_tool_error_mm'] = sample.get('tool_position_error_mm')
                self.save()
                if arm_motion:
                    require(abs(final[0]) < 1.5708-math.radians(1.),
                            f'{stage} approached the joint 1 limit during settling.')
                    require(sample['max_error_rad'] <= .02,
                            f'{stage} deviated more than 0.02 rad from the endpoint during settling.')
                if sample['max_error_rad'] <= .002:
                    if stable_since is None:
                        stable_since = now
                    if not timeout or now-stable_since >= .5:
                        progress['settling_time_s'] = now-started
                        progress['success'] = True
                        self.save()
                        return self.node.scene()
                else:
                    stable_since = None
                if not timeout or now-started >= timeout:
                    progress['settling_time_s'] = now-started
                    raise RuntimeError(f'{stage} finished outside its 0.002 rad endpoint tolerance.')
        finally:
            if not arm_motion:
                self.arm_hold=None
            self.save()

    def prepare(self):
        self.phase='planning pickup and release'
        started=time.monotonic()
        x, y, _ = xyz(self.models[self.cylinder_id])
        planning_diagnostics.install(c, self.output.with_suffix('.planning.jsonl'), drop)
        mode=os.environ.get('SORTING_PICKUP_PLANNER','improved')
        watch=getattr(self.node,'memory_watch',None)
        kin = self.preview.kin
        solve = kin.solve

        def timed_solve(*args, **kwargs):
            began = time.monotonic()
            try:
                return solve(*args, **kwargs)
            finally:
                if hasattr(self.node, 'timing'):
                    self.node.timing('pickup arm IK', began)

        kin.solve = timed_solve
        try:
            pickup,planned,selection=candidate_planner.choose(
                self.preview,x,y,self.fixtures,self.destination,c,p,mode=mode,
                evidence_dir=self.output.with_suffix('.candidates'),
                check=watch.check if watch else available_memory,prepared=getattr(self,'prepared',None))
        finally:
            kin.solve = solve
            self.record.setdefault('planning_wall_s', {})['pickup_and_release'] = time.monotonic() - started
        self.record['candidate_selection']=selection
        self.record['planned_release'] = planned
        return pickup

    def grip_path(self, scene, aperture):
        _, current = self.joints(scene)
        goal = self.preview.jaw(aperture)
        return p.timed_path([current, [goal[name] for name in p.GRIPPER]], p.GRIPPER, 4.)

    def attached_scene(self, scene, observed):
        cylinder = next(obj for obj in scene.world.collision_objects if obj.id == self.cylinder_id)
        cylinder.pose = measured_pose(observed)
        tool = c.held.read_tool_pose(self.node.call, scene.robot_state)
        attachment, relation = p.attach_to_grasp(cylinder, tool)
        scene.world.collision_objects = [obj for obj in scene.world.collision_objects if obj.id != self.cylinder_id]
        scene.robot_state.attached_collision_objects = [attachment]
        return scene, drop.CylinderIK(self.preview.kin, relation)

    def lift(self, scene, observed, height, duration, initial):
        scene, _ = self.attached_scene(scene, observed)
        arm, _ = self.joints(scene)
        kin = self.preview.kin
        origin, axis, *_ = kin.fk(arm)
        knots = [arm]
        ik_started = time.monotonic()
        for z in np.linspace(0., height, round(height/(.00025 if initial else .0005))+1)[1:]:
            target = origin + [0.,0.,z]
            q = kin.solve(target, axis, knots[-1], 100)
            require(np.linalg.norm(kin.fk(q)[0]-target) <= .00015 and max(abs(q-knots[-1])) <= .04,
                    'Measured lift IK missed the vertical target.')
            knots.append(q)
        if hasattr(self.node,'timing'):
            self.node.timing('measured lift IK', ik_started)
        path = p.timed_path(knots, p.ARM, duration)
        check = drop.ContactCheck(p.local_scene(scene,self.preview.model),
                                  distance=getattr(self,'execution_distances',True))
        attachment = scene.robot_state.attached_collision_objects[0]
        relation = p.pose_transform(attachment.object.pose)
        def inspect(state):
            local = check.local
            local.set_current_state(state)
            transform = p.pose_transform(local.current_state.get_pose(c.held.TOOL_LINK)) @ relation
            bottom = c.bottom_gap(transform)
            local.allowed_collision_matrix.set_entry(self.cylinder_id, c.TABLE, initial and bottom < .00015)
            require(bottom >= (-.00015 if initial else .0025), 'The measured cylinder violates table clearance.')
            q = np.array([p.joint_values(state)[n] for n in p.ARM])
            require(np.linalg.norm(kin.fk(q)[0][:2]-origin[:2]) <= .0002, 'The lift departed the vertical path.')
            check(state)
        return self.execute('initial 5 mm lift' if initial else 'extra 20 mm lift', path, scene,
                            collision=inspect, arm_cap=True)

    def cylinder_pose(self):
        # Keep the continuous safety monitor subscribed while performing
        # an independent one-shot read on a separate transport node.
        started = time.monotonic()
        try:
            return read_poses(GazeboNode(),{self.cylinder_id})[self.cylinder_id]
        finally:
            if hasattr(self.node,'timing'):
                self.node.timing('Gazebo independent cylinder pose', started)

    def observe_controller_result(self, stage, received_s, feedback_sim_s, pose_sim_s):
        """Provide a completion fence to runners that correlate Gazebo observations."""

    def lift_observation(self):
        return self.cylinder_pose()

    def sync(self, position):
        scene = self.node.scene()
        obj = next(o for o in scene.world.collision_objects if o.id == self.cylinder_id)
        obj.pose = measured_pose(position)
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [obj]
        require(self.node.call(ApplyPlanningScene, '/apply_planning_scene', request).success,
                'MoveIt rejected the measured cylinder pose.')
        after = self.node.scene()
        recovered = next(o for o in after.world.collision_objects if o.id == self.cylinder_id)
        require(math.dist(xyz(recovered.pose),xyz(position)) <= .0001 and
                abs(np.dot(quaternion(recovered.pose), quaternion(position))) > .999999,
                'MoveIt cylinder readback differs from Gazebo.')
        self.node.private_world = []
        return after

    def plan_staged_return(self, scene):
        arm, _ = self.joints(scene)
        kin = self.preview.kin
        origin, axis, *_ = kin.fk(arm)
        knots = [arm]
        for z in np.linspace(.0005,.040,80):
            target = origin + [0.,0.,z]
            q = kin.solve(target,axis,knots[-1],100)
            require(np.linalg.norm(kin.fk(q)[0]-target) <= .00015 and max(abs(q-knots[-1])) <= .04,
                    'The 40 mm retreat failed vertical IK validation.')
            knots.append(q)
        local = drop.ContactCheck(p.local_scene(scene,self.preview.model),
                                  distance=getattr(self,'execution_distances',True))
        def inspect(state):
            q = np.array([p.joint_values(state)[n] for n in p.ARM])
            require(np.linalg.norm(kin.fk(q)[0][:2]-origin[:2]) <= .0002,
                    'The checked retreat departs from its vertical path.')
            local(state)
        risen = deepcopy(scene)
        risen.robot_state = p.state_at(scene.robot_state,knots[-1])
        cylinder = next(o for o in scene.world.collision_objects if o.id == self.cylinder_id)
        to_home, _ = p.plan_transit(self.node, risen, cylinder, np.asarray(c.reset.INITIAL),
                                    lambda q: local(p.state_at(risen.robot_state,q)))
        return origin, p.timed_path(knots,p.ARM,11.), to_home, inspect, risen

    def staged_return(self, scene):
        origin, retreat, to_home, inspect, _ = self.plan_staged_return(scene)
        kin = self.preview.kin
        current = self.execute('40 mm staged retreat',retreat,scene,collision=inspect)
        actual_retreat = kin.fk(self.joints(current)[0])[0]-origin
        self.record['return_rise_mm'] = 1000*float(actual_retreat[2])
        self.execute('OMPL return',to_home,current,free=True)
        final_error = max(abs(self.joints(self.node.scene())[0]-c.reset.INITIAL))
        self.record['saved_start_error_rad'] = float(final_error)
        require(final_error <= .002, 'The returned arm is outside the saved-start tolerance.')

    def validate_release(self, pose):
        """Optional scene-specific constraint before sending the opening goal."""

    def validate_settled(self, pose):
        """Optional scene-specific constraint before starting retreat."""

    def respawn_next(self):
        self.phase='scene reset preflight'
        self.check_pose_feed()
        scene=self.node.scene();arm,grip=self.joints(scene)
        require(max(abs(arm-c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,
                'Scene reset requires saved start and open gripper')
        require(not scene.robot_state.attached_collision_objects,'Scene reset found an attachment')
        snap=self.feedback.snapshot();now=time.monotonic()
        require(all(now-snap.get(k,0.)<=1. for k in ('arm_stamp','joint_stamp','gripper_stamp')),
                'Scene reset requires fresh feedback')
        require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),
                'Scene reset requires stationary arm feedback')
        next_number=self.sample_index+1 if self.reset_to_same_sample else self.sample_index+2
        if next_number<=20:
            spec=objects(load(),self.next_pick.x,self.next_pick.y,self.next_pick.color)[-1]
            proposed=deepcopy(scene)
            cylinder=next(o for o in proposed.world.collision_objects if o.id==self.cylinder_id)
            cylinder.pose=c.pose(*spec.xyz)
            require(p.clear(p.local_scene(proposed,self.preview.model),proposed.robot_state),
                    'The next cylinder pose would collide with the arm')
        ledger=IdentityLedger(self.output.with_name('identities.json'))
        fresh_reset = os.environ.get('SORTING_FRESH_RESET_READBACK') == '1'
        self.record['fresh_reset_readback'] = fresh_reset
        fresh_transactions = os.environ.get('SORTING_FRESH_RESET_TRANSPORT') == '1'
        self.record['fresh_reset_transactions'] = fresh_transactions
        reset = InstanceReset(InstanceBackend(self.node, self.gz, fresh_readback=fresh_reset,
                                              fresh_transactions=fresh_transactions), ledger, self.event)
        reset.remove(self.cylinder_id)
        if next_number<=20:
            identity=reset.spawn(spec,next_number)
            self.record['next_sample']={'index':next_number,'identity':identity,
                                        'color':spec.color,'xyz_m':list(spec.xyz)}
        else:
            self.record['next_sample']=None
        self.record['reset_complete']=True
        self.save()

    def run(self):
        first = latest = None
        started = time.monotonic()

        def observe(message):
            nonlocal first, latest
            sim_time = message.sim_time.sec + 1e-9 * message.sim_time.nsec
            latest = (time.monotonic(), sim_time, int(message.iterations))
            if first is None:
                first = latest

        topic = f'{WORLD}/stats'
        clock = GazeboNode()
        subscribed = clock.subscribe(WorldStatistics, topic, observe)
        self.node.cycle_timings = self.record.setdefault('service_and_planner_timings', {})
        try:
            return self._run()
        finally:
            end = time.monotonic()
            last = latest
            timing = {'wall_s': end-started}
            if (first is not None and last is not None and end-last[0] <= 1.
                    and last[1] > first[1] and last[2] > first[2] and last[0] > first[0]):
                timing['sim_s'] = last[1]-first[1]
                timing['clock_start_delay_s'] = first[0]-started
                timing['clock_sample_wall_s'] = last[0]-first[0]
                timing['real_time_factor'] = timing['sim_s']/timing['clock_sample_wall_s']
            else:
                timing['sim_timing_unavailable'] = 'Fresh advancing Gazebo world statistics unavailable'
            self.record['cycle_timing'] = timing
            self.node.cycle_timings = None
            if subscribed:
                clock.unsubscribe(topic)
            self.save()

    def _run(self):
        feed_started = time.monotonic()
        # Feed verification before the expensive private pickup planning.
        cutoff = time.monotonic()+5.
        while not self.trace.samples and time.monotonic() < cutoff:
            rclpy.spin_once(self.node,timeout_sec=.05)
        self.check_pose_feed(seated=True)
        self.record['initial_pose_wait_wall_s'] = time.monotonic()-feed_started
        _, _, _, pick, balance = self.prepare()
        self.grasp_axis=balance['axis']
        current = self.node.scene()
        self.save()
        current = self.execute('0.025 rad pre-close',self.grip_path(current,1.-.025/1.14),current,seated=True)
        try:
            current = self.execute('free-space pregrasp',pick['transit'],current,seated=True,free=True)
        except PreMotionPathRejected as first:
            self.record.setdefault('approach_rejections',[]).append(str(first));self.save()
            current=self.sync(self.cylinder_pose())
            target=np.asarray(pick['descent'].points[0].positions)
            obj=next(o for o in current.world.collision_objects if o.id==self.cylinder_id)
            checker=drop.ContactCheck(p.local_scene(current,self.preview.model))
            try:
                replacement,_=p.plan_transit(self.node,current,obj,target,
                    lambda q:checker(p.state_at(current.robot_state,q)),max_attempts=2)
                current=self.execute('free-space pregrasp',replacement,current,seated=True,free=True)
            except (PreMotionPathRejected,c.Rejected) as error:
                self.record.setdefault('approach_rejections',[]).append(str(error));self.save()
                raise PreMotionPathRejected('Approach candidate replanning exhausted: '+str(error)) from error
            except RuntimeError as error:
                if not str(error).startswith('Transit failed validation:'):raise
                self.record.setdefault('approach_rejections',[]).append(str(error));self.save()
                raise PreMotionPathRejected('Approach candidate replanning exhausted: '+str(error)) from error
        current = self.execute('40 mm pickup descent',pick['descent'],current,seated=True,arm_cap=True)
        closing = drop.ContactCheck(p.local_scene(current,self.preview.model),
                                    distance=getattr(self,'execution_distances',True))
        for finger in ('finger_1','finger_2'):
            closing.local.allowed_collision_matrix.set_entry(finger,self.cylinder_id,True)
        current = self.execute('closure',pick['closure'],current,collision=closing,closing_axis=balance['axis'])
        self.held_xy_guard=xyz(self.cylinder_pose())
        self.record['closure_end_cylinder_xyz_m']=self.held_xy_guard
        self.save()
        return self.run_after_closure(current)

    def run_after_closure(self,current):
        seated = self.cylinder_pose()
        first_duration, extra_duration = LIFT_DURATIONS[getattr(self,'lift_timing','reference')]
        current = self.lift(current,seated,.005,first_duration,True)
        seen = self.lift_observation()
        rise = seen.position.z-self.models[self.cylinder_id].position.z
        self.record['first_lift_mm'] = 1000*rise
        if rise < .004:
            self.record['failed_first_lift'] = True
            self.save()
            raise RuntimeError('Cylinder failed first lift: measured rise below 4 mm.')
        require(rise <= .006, 'Measured first lift exceeded 6 mm; keep the scene still.')
        current = self.lift(current,seen,.020,extra_duration,False)
        seen = self.lift_observation()
        rise = seen.position.z-self.models[self.cylinder_id].position.z
        self.record['total_lift_mm'] = 1000*rise
        require(.023 <= rise <= .027, 'Measured cylinder failed to rise to carry height.')
        return self.run_after_lift(current, seen)

    def run_after_lift(self, current, seen):
        with_payload, ik = self.attached_scene(deepcopy(current),seen)
        start, _ = self.joints(current)
        aim = (0,0,*self.destination.xyz[:2])
        self.phase='planning carry'
        carry_started=time.monotonic()
        record = None
        prepared = getattr(self,'prepared',None)
        if prepared is not None and 'path' in prepared:
            path = prepared.pop('path')
            try:
                record = self.preview.check_prepared_carry(
                    with_payload, ik, start, path, self.record['planned_release'], self.destination)
                route = path, path.points[-1].positions
            except c.Rejected as error:
                self.record['prepared_carry_rejection'] = str(error)
                self.check_pose_feed()
        if record is None:
            record, route = self.preview.evaluate(aim,(ik,start,with_payload.robot_state,None,None),
                                                  self.fixtures,self.destination.yaw)
        self.record.setdefault('planning_wall_s',{})['measured_carry']=time.monotonic()-carry_started
        require(record['full_preview'], f'Measured carry failed validation. {record["reason"]}')
        self.record['measured_carry_preview'] = record
        carry, _ = route
        grip=self.joints(current)[1]
        self.carry_watch=(p.pose_transform(with_payload.robot_state.attached_collision_objects[0].object.pose),grip)
        try:
            current = self.execute('free-space carry',carry,with_payload,free=True)
        finally:
            self.carry_watch=None
        released = self.cylinder_pose()
        gap,bottom,_ = geometry(released,self.destination)
        distance = math.dist(xyz(released)[:2],self.destination.xyz[:2])
        require(gap >= 0. and distance <= .010 and
                drop.bins.RIM+.005 <= bottom <= self.destination.floor_z_m+.040,
                'Measured release pose fails the XY, rim or drop-height requirement.')
        self.validate_release(released)
        self.record['release_error_mm'] = 1000*distance
        self.record['release_xyz_m'] = xyz(released)
        self.record['release_drop_mm'] = 1000*(bottom-self.destination.floor_z_m)
        self.record['release_above_rim_mm'] = 1000*(bottom-drop.bins.RIM)
        payload, _ = self.attached_scene(current,released)
        self.trace.clear()
        # Keep an observed fresh cylinder sample available before commanding open.
        release_wait_started = time.monotonic()
        limit = release_wait_started+2.
        while not self.trace.samples and time.monotonic() < limit:
            time.sleep(.02)
        self.record['release_pose_wait_wall_s'] = time.monotonic()-release_wait_started
        self.record['hold_duration_s']=time.monotonic()-self.closure_completed_monotonic
        self.save()
        self.held_gripper_target=None
        self.execute('open for drop',self.grip_path(payload,1.),payload)
        drop_started = time.monotonic()
        samples, settled = self.trace.settled(self.destination)
        self.record['drop_settle_wall_s'] = time.monotonic()-drop_started
        result = test_result(self.destination,(0.,0.),samples,settled)
        self.record['drop'] = result
        require(result['contained'], 'The cylinder did not settle in the correct bin.')
        self.validate_settled(samples[-1][1])
        self.staged_return(self.sync(samples[-1][1]))
        self.sync(self.cylinder_pose())
        self.respawn_next()
        self.record['complete'] = True


def main(args):
    config = load()
    trial = json.loads(args.drop_record.read_text())
    fixture_names = {spec.name for spec in objects(config) if spec.floor_z_m is not None}
    require(len(fixture_names) >= 2 and trial.get('pick_pose_restored') is True,
            'A verified two-bin scene and completed cylinder-only tests are required.')
    required = {('sorting_bin_red',(0.,0.)), ('sorting_bin_red',(10.,0.)),
                ('sorting_bin_red',(-10.,0.)), ('sorting_bin_red',(0.,10.)),
                ('sorting_bin_red',(0.,-10.)), ('sorting_bin_green',(0.,0.)),
                ('sorting_bin_green',(10.,0.)), ('sorting_bin_blue',(0.,0.))}
    passed = {(r['bin'],tuple(r['offset_mm'])) for r in trial['trials'] if r.get('contained')}
    require(required <= passed, 'The user-selected drop cases are not all recorded as contained.')
    with args.output.open('x') as stream:
        stream.write('{}\n')
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node = PlanNode()
    cycle = None
    try:
        cycle = OneCycle(node,GazeboNode(),args.output,config)
        cycle.run()
    except BaseException as error:
        if cycle is not None:
            cycle.record['stop_reason'] = str(error)
        raise
    finally:
        if cycle is not None:
            cycle.save()
            cycle.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-one-cycle',required=True,action='store_true')
    parser.add_argument('--drop-record',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    main(parser.parse_args())
