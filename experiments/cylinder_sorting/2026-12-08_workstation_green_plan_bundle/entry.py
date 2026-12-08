"""Plan a detached GREEN-1 entry in a private MoveIt scene using archived feedback."""

import argparse
from copy import deepcopy
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from xml.etree import ElementTree

import numpy as np
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from robot_arm_control import plan_measured_pick as p
from robot_arm_control.actuator_profile import LIMITS, VELOCITIES, apply as apply_actuator, apply_velocity
from robot_arm_control.mass_profile import apply as apply_mass
from robot_arm_control.validate_local_grasps import Kinematics

from bundle import JOINT_TOL_RAD, describe_trajectory, digest, read_json, require, validate, verify_snapshot, write_json

EXPERIMENTS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(EXPERIMENTS/'2026-12-01_batch16'))
from one_cycle import drop, scaled_timing, time_free_space


def planner_config(command):
    for field in ('--robot-model  realistic', '--actuator-profile  provisional', '--performance-profile  velocity-1'):
        require(field in command, f'Missing archived model selection: {field}')
    config = (MoveItConfigsBuilder('robotic_arm_assembly', package_name='six_dof_robot_moveit_config')
              .robot_description(file_path='config/Robotic Arm Assembly.urdf.xacro')
              .robot_description_semantic(file_path='config/Robotic Arm Assembly.srdf').to_moveit_configs())
    config.robot_description['robot_description'] = apply_velocity(apply_actuator(
        apply_mass(config.robot_description['robot_description'], 'realistic'), 'provisional'), 'velocity-1')
    limits = config.joint_limits['robot_description_planning']['joint_limits']
    for name in LIMITS:
        limits[name]['max_velocity'] = VELOCITIES['velocity-1']
    data = config.to_dict()
    data.update(use_sim_time=False, planning_pipelines={'pipeline_names': ['ompl']},
                planning_scene_monitor_options={'wait_for_initial_state_timeout': 0.0},
                allow_trajectory_execution=False, moveit_manage_controllers=False)
    data.pop('moveit_simple_controller_manager', None)
    return data


def populate(monitor, scene):
    with monitor.read_write() as local:
        for obj in scene.world.collision_objects:
            local.apply_collision_object(deepcopy(obj))
        acm = scene.allowed_collision_matrix
        for name, row in zip(acm.entry_names, acm.entry_values, strict=True):
            for other, allowed in zip(acm.entry_names, row.enabled, strict=True):
                local.allowed_collision_matrix.set_entry(name, other, bool(allowed))
        local.set_current_state(scene.robot_state)
        require({obj.id for obj in local.planning_scene_message.world.collision_objects} ==
                {obj.id for obj in scene.world.collision_objects},
                'Planner could not load every archived collision object')


class LocalPlanningAction:
    """Supply the existing plan-only MoveGroup request to an in-process planner."""

    def __init__(self, moveit, identity):
        self.moveit = moveit
        self.identity = identity
        self.component = moveit.get_planning_component('arm')
        self.params = PlanRequestParameters(moveit, 'green_entry')

    def action(self, action_type, name, goal):
        request = goal.request
        require(action_type is MoveGroup and name == '/move_action' and goal.planning_options.plan_only,
                'Offline adapter accepts only plan-only MoveGroup requests')
        objects = goal.planning_options.planning_scene_diff.world.collision_objects
        require(len(objects) == 1 and objects[0].id == self.identity,
                'Transit requested an unverified world modification')
        require(request.group_name == 'arm' and request.pipeline_id == 'ompl',
                'Unexpected planner or joint group in the transit request')
        with self.moveit.get_planning_scene_monitor().read_write() as local:
            local.set_current_state(request.start_state)
            self.component.set_start_state(robot_state=local.current_state)
        require(self.component.set_goal_state(motion_plan_constraints=request.goal_constraints),
                'Local OMPL rejected the saved-start goal constraints')
        params = self.params
        params.planning_pipeline = request.pipeline_id
        params.planning_time = request.allowed_planning_time
        params.planning_attempts = request.num_planning_attempts
        params.max_velocity_scaling_factor = request.max_velocity_scaling_factor
        params.max_acceleration_scaling_factor = request.max_acceleration_scaling_factor
        planned = self.component.plan(single_plan_parameters=params)
        result = MoveGroup.Result()
        if planned:
            result.error_code.val = 1
            result.planned_trajectory = planned.trajectory.get_robot_trajectory_msg(p.ARM)
        return SimpleNamespace(result=result)


def generate(bundle, reference, output):
    require(os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'OFF',
            'Use ROS_AUTOMATIC_DISCOVERY_RANGE=OFF for the offline planner')
    validate(bundle)
    manifest = read_json(bundle/'bundle.json')
    observed = read_json(bundle/'observed-start.json')
    nominal = manifest['expected_start_and_scene']
    # Admit the archived object poses separately from the deliberately different entry joints.
    verify_snapshot(nominal, dict(observed, joints=nominal['joints']))
    require(set(observed['joints']) == set(nominal['joints']) and
            all(math.isfinite(position) for position in observed['joints'].values()),
            'Missing or invalid archived entry joints')
    require(max(abs(observed['joints'][name]) for name in p.GRIPPER) <= JOINT_TOL_RAD,
            'Archived entry did not have an open gripper')
    preflight = reference/'stage/lift-feedback-preflight.json'
    require(digest(preflight) == manifest['source_files_sha256']['stage/lift-feedback-preflight.json'],
            'Reference observer preflight differs from bundle evidence')
    frame, = [row['observer_frame'] for row in read_json(preflight)['checks']
              if row['phase'] == 'stationary_preflight']
    require({name: values[1] for name, values in frame['joints'].items()} == observed['joints'],
            'Entry joints differ from the recorded observer frame')
    scene_file = bundle/'planning-scene.cdr'
    scene = deserialize_message(scene_file.read_bytes(), PlanningScene)
    identity_world_transform = all(
        row.header.frame_id == row.child_frame_id == 'world'
        and not any((row.transform.translation.x, row.transform.translation.y, row.transform.translation.z,
                     row.transform.rotation.x, row.transform.rotation.y, row.transform.rotation.z))
        and row.transform.rotation.w == 1 for row in scene.fixed_frame_transforms)
    require(not scene.robot_state.attached_collision_objects and not scene.world.octomap.octomap.data
            and not scene.allowed_collision_matrix.default_entry_names and identity_world_transform
            and all(row.padding == 0 for row in scene.link_padding)
            and all(row.scale == 1 for row in scene.link_scale),
            'Archived scene has features not supported by the return routine scene loader')
    identity = manifest['identity']
    cylinder, = [obj for obj in scene.world.collision_objects if obj.id == identity]
    start = np.array([observed['joints'][name] for name in p.ARM])
    goal = np.array([nominal['joints'][name] for name in p.ARM])
    scene.robot_state = p.state_at(scene.robot_state, start,
                                   {name: observed['joints'][name] for name in p.GRIPPER})
    data = planner_config((reference/'commands.txt').read_text())
    urdf = data['robot_description']
    srdf = data['robot_description_semantic']
    kin = Kinematics(ElementTree.fromstring(urdf), scene.robot_state)
    moveit = MoveItPy(node_name='green_entry_offline', config_dict=data, provide_planning_service=False)
    populate(moveit.get_planning_scene_monitor(), scene)
    local = p.local_scene(scene, moveit.get_robot_model())
    checker = drop.ContactCheck(local)

    def inspect(joints):
        if (not np.isfinite(joints).all() or np.any(joints < kin.low) or np.any(joints > kin.high)):
            raise RuntimeError('Entry replay reached an invalid or out-of-bounds joint state')
        checker(p.state_at(scene.robot_state, joints))

    inspect(start)
    inspect(goal)
    planner = LocalPlanningAction(moveit, identity)
    path, transit_samples = p.plan_transit(planner, scene, cylinder, goal, inspect)
    entry, timing_scale, peaks = scaled_timing(time_free_space(path), .15, .60)
    start_error = float(max(abs(start-np.asarray(entry.points[0].positions))))
    goal_error = float(max(abs(goal-np.asarray(entry.points[-1].positions))))
    require(start_error <= JOINT_TOL_RAD and goal_error <= JOINT_TOL_RAD,
            'Entry trajectory does not connect the archived and bundle starts')
    sample_period = .005
    inspect(start)
    for q in np.linspace(start, entry.points[0].positions, 7):
        inspect(q)
    replay_samples = p.replay(entry, inspect, .15, .60, sample_period=sample_period)
    for q in np.linspace(entry.points[-1].positions, goal, 7):
        inspect(q)
    output.mkdir()
    path_file = output/'green-1-entry.cdr'
    path_file.write_bytes(serialize_message(entry))
    write_json(output/'green-1-entry.json', describe_trajectory(path_file, p.ARM))
    (output/'robot-model.urdf').write_text(urdf)
    (output/'robot-model.srdf').write_text(srdf)
    write_json(output/'validation.json', dict(scope='offline sampled collision and joint limit validation',
        planner='MoveIt OMPL via existing plan_transit and restart return retiming', identity=identity,
        source_bundle_sha256=digest(bundle/'bundle.json'), source_scene_sha256=digest(scene_file),
        model_source='Installed MoveIt configuration reconstructed from archived realistic/provisional/velocity-1 selection',
        archived_model_payload_available=False, robot_urdf_sha256=digest(output/'robot-model.urdf'),
        robot_srdf_sha256=digest(output/'robot-model.srdf'), ompl_planner_settings=data['ompl'],
        start_observer_iteration=frame['iteration'], archived_joint_positions_rad=observed['joints'],
        entry_start_rad=list(entry.points[0].positions), bundle_start_rad=goal.tolist(),
        entry_end_rad=list(entry.points[-1].positions), maximum_start_error_rad=start_error,
        maximum_endpoint_error_rad=goal_error, endpoint_tolerance_rad=JOINT_TOL_RAD,
        waypoint_count=len(entry.points), duration_s=p.time_seconds(entry.points[-1]),
        transit_checks=transit_samples, retimed_collision_samples=replay_samples,
        junction_samples=14, sample_period_s=sample_period,
        minimum_sampled_clearance_mm=checker.millimetres(),
        additional_analytic_retiming_factor=timing_scale,
        peak_velocity_rad_s=peaks[0], peak_acceleration_rad_s2=peaks[1]))
    del planner, local, moveit


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('bundle', type=Path)
    cli.add_argument('reference_capture', type=Path)
    cli.add_argument('output', type=Path)
    args = cli.parse_args()
    generate(args.bundle, args.reference_capture, args.output)
