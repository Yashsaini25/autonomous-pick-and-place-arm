"""Export and validate a nominal GREEN-1 plan from an archived stationary capture."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import shutil

from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory

ARM = [f'joint_{i}' for i in range(1, 6)]
GRIPPER = [f'gripper_joint_{i}' for i in range(1, 5)] + [
    'gripper_guide_left_joint', 'gripper_guide_right_joint']
JOINT_TOL_RAD = .002
POSITION_TOL_M = .0001
ORIENTATION_TOL_RAD = .002
STAGES = (
    ('approach', 5, ARM, 'Reusable candidate after current start and scene verification'),
    ('descent', 1, ARM, 'Reusable candidate after pregrasp state and seated-cylinder verification'),
    ('closure', 2, GRIPPER, 'Nominal command; requires live contact and grasp verification'),
    ('initial_lift', 3, ARM, 'Preview only; current execution builds a measured 5 mm lift'),
    ('extra_lift', 4, ARM, 'Preview only; current execution builds a measured 20 mm lift'),
    ('carry', 9, ARM, 'Candidate only; measured post-lift joints and attachment must pass revalidation'),
    ('release_opening', 10, GRIPPER, 'Preview only; opening starts from the measured gripper state'),
    ('retreat', 12, ARM, 'Preview only; current execution replans against the settled cylinder'),
    ('return_home', 13, ARM, 'Retimed preview only; current execution replans against the settled cylinder'),
)
LIVE_INPUTS = {
    'admission': 'Fresh advancing arm, joint and gripper feedback, independent ROS clock and same-iteration observer, '
                 'verified current scene and controllers, actuator guard, interlock and memory checks.',
    'preclose': 'Build the pre-close command from measured gripper position; retain seated-object and arm-hold checks.',
    'approach_and_descent': 'Recheck measured start/endpoint joints, current collision scene, seated cylinder and '
                            'passive objects before reusing these candidate paths.',
    'closure': 'Confirm measured gripper and arm state, fresh cylinder pose and grasp/contact outcome.',
    'initial_and_extra_lift': 'Measure tool-to-cylinder transform, joints and pose at each lift boundary; '
                              'rebuild and collision-check the lifts and verify the achieved rise.',
    'carry': 'Revalidate against measured carry start, measured tool-to-cylinder transform and current scene. '
             'Keep live tracking, attachment monitoring, and independent clock and observer checks.',
    'release_and_settle': 'Verify measured release position, rim/drop clearance and occupancy; open from measured jaw '
                          'state; measure settled pose, containment and clearance.',
    'retreat_and_return': 'Use measured settled collision geometry and measured joint starts for retreat and return. '
                          'Verify final joints, scene and passive objects independently.',
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_json(file):
    return json.loads(file.read_text())


def write_json(file, data):
    file.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def pose_dict(pose):
    return dict(xyz=[pose.position.x, pose.position.y, pose.position.z],
                quaternion=[pose.orientation.x, pose.orientation.y,
                            pose.orientation.z, pose.orientation.w])


def scene_snapshot(scene):
    joint = scene.robot_state.joint_state
    require(len(joint.name) == len(joint.position) == len(set(joint.name)),
            'Invalid or duplicate scene joint names')
    objects = {obj.id: pose_dict(obj.pose) for obj in scene.world.collision_objects}
    require(len(objects) == len(scene.world.collision_objects), 'Duplicate scene objects')
    geometry = {}
    for obj in scene.world.collision_objects:
        converted = dict(message_to_ordereddict(obj))
        for key in ('id', 'pose', 'header', 'operation'):
            del converted[key]
        geometry[obj.id] = dict(frame=obj.header.frame_id, **converted)
    scene_fields = message_to_ordereddict(scene)
    return dict(joints=dict(zip(joint.name, joint.position, strict=True)), objects=objects,
                geometry=geometry, robot_model=scene.robot_model_name,
                allowed_collisions=message_to_ordereddict(scene.allowed_collision_matrix),
                fixed_frames=scene_fields['fixed_frame_transforms'],
                world_octomap=scene_fields['world']['octomap'],
                link_padding=scene_fields['link_padding'], link_scale=scene_fields['link_scale'],
                scene_is_diff=scene.is_diff, robot_state_is_diff=scene.robot_state.is_diff,
                attached_objects=[attached.object.id for attached in scene.robot_state.attached_collision_objects])


def verify_pose(expected, observed, label):
    a, b = expected['xyz'], observed['xyz']
    qa, qb = expected['quaternion'], observed['quaternion']
    require(len(a) == len(b) == 3 and len(qa) == len(qb) == 4
            and all(map(math.isfinite, (*a, *b, *qa, *qb)))
            and all(math.isclose(math.hypot(*q), 1., abs_tol=1e-6) for q in (qa, qb)),
            f'Invalid pose for {label}')
    dot = abs(math.fsum(x*y for x, y in zip(qa, qb, strict=True)) /
              (math.hypot(*qa)*math.hypot(*qb)))
    angle = 2*math.acos(min(1., dot))
    require(math.dist(a, b) <= POSITION_TOL_M and angle <= ORIENTATION_TOL_RAD,
            f'Object pose mismatch for {label}: {math.dist(a, b)*1000:.6f} mm, {angle:.6f} rad')


def verify_snapshot(expected, observed):
    joints = observed['joints']
    require(set(joints) == set(expected['joints']) and all(map(math.isfinite, joints.values())),
            'Missing, unexpected, or invalid start joints')
    worst = max(joints, key=lambda name: abs(joints[name]-expected['joints'][name]))
    error = abs(joints[worst]-expected['joints'][worst])
    require(error <= JOINT_TOL_RAD, f'Start state mismatch at {worst}: {error:.9f} rad')
    require(observed['objects'].keys() == expected['objects'].keys(), 'Object identities differ')
    for name, wanted in expected['objects'].items():
        verify_pose(wanted, observed['objects'][name], name)
    for key in ('geometry', 'robot_model', 'allowed_collisions', 'fixed_frames', 'world_octomap',
                'link_padding', 'link_scale', 'scene_is_diff', 'robot_state_is_diff', 'attached_objects'):
        require(observed[key] == expected[key], f'Scene assumption mismatch: {key}')


def saved_gazebo_poses(log):
    _, section = log.split('Independent Gazebo readback\n', 1)
    rows, _ = section.split('Independent MoveIt readback\n', 1)
    poses = {}
    for line in rows.splitlines():
        match = re.fullmatch(r'(\S+): XYZ (.*?) m, quaternion (.*)', line)
        require(match is not None, 'Unexpected line in independent Gazebo readback')
        name, xyz, quat = match.groups()
        require(name not in poses, 'Duplicate independent Gazebo readback object')
        poses[name] = dict(xyz=list(map(float, xyz.split())),
                           quaternion=list(map(float, quat.split())))
    return poses


def describe_trajectory(file, joints):
    trajectory = deserialize_message(file.read_bytes(), JointTrajectory)
    names = list(trajectory.joint_names)
    require(len(names) == len(joints) and set(names) == set(joints), f'Unexpected joints in {file.name}')
    require(len(trajectory.points) >= 2, f'Too few points in {file.name}')
    points = []
    previous = -1
    for point in trajectory.points:
        ns = point.time_from_start.sec*1_000_000_000 + point.time_from_start.nanosec
        require(ns > previous and len(point.positions) == len(names), f'Invalid time or positions in {file.name}')
        for values in (point.positions, point.velocities, point.accelerations, point.effort):
            require(len(values) in (0, len(names)) and all(map(math.isfinite, values)),
                    f'Invalid trajectory values in {file.name}')
        previous = ns
        points.append(dict(time_from_start_ns=ns, positions=list(point.positions),
                           velocities=list(point.velocities), accelerations=list(point.accelerations),
                           effort=list(point.effort)))
    require(points[0]['time_from_start_ns'] == 0, f'Missing checked start in {file.name}')
    return dict(file=file.name, sha256=digest(file), joint_names=names,
                header=message_to_ordereddict(trajectory.header), points=points)


def verify_trajectory_chain(trajectories, initial):
    def endpoint(stage, end=0):
        entry = trajectories[stage]
        return dict(zip(entry['joint_names'], entry['points'][end]['positions'], strict=True))
    links = (('approach', 'descent'), ('descent', 'initial_lift'),
             ('initial_lift', 'extra_lift'), ('extra_lift', 'carry'),
             ('carry', 'retreat'), ('retreat', 'return_home'), ('closure', 'release_opening'))
    for left, right in links:
        require(all(abs(value-endpoint(right)[name]) <= JOINT_TOL_RAD
                    for name, value in endpoint(left, -1).items()), f'Inconsistent endpoints: {left} to {right}')
    for stage, end in (('approach', 0), ('return_home', -1), ('release_opening', -1)):
        require(all(abs(value-initial[name]) <= JOINT_TOL_RAD for name, value in endpoint(stage, end).items()),
                f'{stage} endpoint differs from planned nominal start')


def build(run, output):
    stage = run/'stage'
    layout = read_json(stage/'layout.json')
    require(layout == read_json(run/'initial-scene-layout.json'), 'Preloaded and staged layouts differ')
    require(read_json(stage/'status.json')['state'] == 'PLAN_ONLY_PASSED', 'Expected saved plan-only results')
    planning = read_json(stage/'planning.json')
    green, = [row for row in planning['plans'] if row['slot'] == 'GREEN-1']
    identity = green['identity']
    selection = green['selection']
    require(selection['examined'] == 2 and not selection['fallback']
            and green['release']['full_preview'] and green['private_return_checked'],
            'Unexpected GREEN-1 selection evidence')
    candidates = stage/'plan_01_GREEN-1_candidates'
    rejected = [json.loads(line) for line in (candidates/'rejections.jsonl').read_text().splitlines()]
    require([row['candidate'] for row in rejected] == ['fast_01'], 'Cannot establish the selected fast candidate')
    require({path.name for path in candidates.glob('fast_02.trajectory_*.cdr')} ==
            {f'fast_02.trajectory_{i:02}.cdr' for i in range(1, 14)},
            'Unexpected GREEN-1 replay inventory')
    scene_file = candidates/'fast_02.scene.cdr'
    snapshot = scene_snapshot(deserialize_message(scene_file.read_bytes(), PlanningScene))
    require(set(snapshot['joints']) == set(ARM+GRIPPER) and not snapshot['attached_objects']
            and not snapshot['scene_is_diff'] and snapshot['robot_model'] == 'robotic_arm_assembly',
            'Unexpected nominal planning scene')
    expected_models = {row['name']: row for row in layout['objects']}
    require(set(snapshot['objects']) == set(expected_models) | {'ground_plane'}
            and identity in expected_models and expected_models[identity]['color'] == 'green',
            'Private scene differs from preloaded model identities')
    readback = saved_gazebo_poses((run/'stage.log').read_text())
    require(set(readback) == set(expected_models), 'Saved Gazebo object identities differ')
    for name, model in expected_models.items():
        nominal = dict(xyz=model['xyz'], quaternion=[0., 0., math.sin(model['yaw']/2), math.cos(model['yaw']/2)])
        verify_pose(nominal, snapshot['objects'][name], name+' private scene')
        verify_pose(readback[name], snapshot['objects'][name], name+' independent Gazebo readback')

    preflight = read_json(stage/'lift-feedback-preflight.json')
    require(preflight['error'] is None and preflight['identity'] == identity, 'Saved observer preflight did not pass')
    live, = [row for row in preflight['checks'] if row['phase'] == 'stationary_preflight']
    physics_joints = {name: value[1] for name, value in live['observer_frame']['joints'].items()}
    verify_pose(snapshot['objects'][identity], dict(xyz=live['state']['xyz_m'],
                quaternion=live['state']['quaternion']), 'GREEN-1 same-iteration observer')
    observed = dict(snapshot, joints=physics_joints, objects=dict(snapshot['objects'], **readback))
    trajectories = {}
    for role, index, joint_names, use in STAGES:
        file = candidates/f'fast_02.trajectory_{index:02}.cdr'
        trajectories[role] = dict(describe_trajectory(file, joint_names), use=use)
    selected_duration = round(green['release']['carry_duration_s']*1_000_000_000)
    require(trajectories['carry']['points'][-1]['time_from_start_ns'] == selected_duration, 'Selected carry duration mismatch')
    for alternate in (6, 7, 8):
        option = describe_trajectory(candidates/f'fast_02.trajectory_{alternate:02}.cdr', ARM)
        require(option['points'][-1]['time_from_start_ns'] != selected_duration, 'Ambiguous selected carry duration')
    verify_trajectory_chain(trajectories, snapshot['joints'])
    # Use checked pre-close endpoints as a nominal specification, without inventing exported waypoints.
    preclose_goal = dict(zip(trajectories['closure']['joint_names'],
                             trajectories['closure']['points'][0]['positions'], strict=True))
    files = [stage/'planning.json', stage/'layout.json', stage/'lift-feedback-preflight.json',
             run/'stage.log', run/'initial-arm.sdf', candidates/'rejections.jsonl',
             candidates/'fast_02.grasp.json']
    output.mkdir()
    shutil.copyfile(scene_file, output/'planning-scene.cdr')
    for record in trajectories.values():
        shutil.copyfile(candidates/record['file'], output/record['file'])
    write_json(output/'trajectories.json', trajectories)
    write_json(output/'observed-start.json', dict(observed,
        provenance='Saved same-iteration observer joints and independent Gazebo object readback; MoveIt geometry from private scene',
        observer_frame=live['observer_frame']))
    write_json(output/'bundle.json', dict(schema=1, scope='offline_nominal_preview', slot=green['slot'],
        source=green['source'], identity=identity, candidate='fast_02', scene_sha256=digest(scene_file),
        expected_start_and_scene=snapshot, layout=layout,
        occupied_slots_at_start=[], passive_cylinders=[name for name,row in expected_models.items()
                                                      if row['cylinder'] and name != identity],
        initial_controller_states={'arm_controller':'active','gripper_controller':'active',
                                   'joint_state_broadcaster':'active'},
        thresholds=dict(compare_start_rad=JOINT_TOL_RAD, compare_pose_m=POSITION_TOL_M,
                        compare_orientation_rad=ORIENTATION_TOL_RAD, freshness_s=.100,
                        attachment_error_m=.004, arm_tracking_rad=.02),
        release=green['release'], forecast_settled_xyz_m=green['private_settled_xyz_m'],
        preclose=dict(saved_trajectory=False, nominal_goal_rad=preclose_goal),
        trajectory_files={role: dict(file=record['file'], sha256=record['sha256'], use=record['use'])
                          for role, record in trajectories.items()},
        excluded_replays={'fast_01': 'Rejected descent candidate', 'fast_02.trajectory_06–08.cdr':
                          'Unselected carry trials', 'fast_02.trajectory_11.cdr': 'Raw return before retiming'},
        live_dependencies=LIVE_INPUTS,
        source_files_sha256={str(path.relative_to(run)): digest(path) for path in files}))


def validate(bundle, observed=None):
    info = read_json(bundle/'bundle.json')
    snapshot = info['expected_start_and_scene']
    file = bundle/'planning-scene.cdr'
    require(digest(file) == info['scene_sha256'], 'Saved planning scene hash mismatch')
    saved_scene = scene_snapshot(deserialize_message(file.read_bytes(), PlanningScene))
    verify_snapshot(snapshot, saved_scene)
    tracks = read_json(bundle/'trajectories.json')
    for role, _, names, _ in STAGES:
        record = info['trajectory_files'][role]
        archived = describe_trajectory(bundle/record['file'], names)
        require(archived['sha256'] == record['sha256'] and tracks[role] == dict(archived, use=record['use']),
                f'Bundle trajectory data mismatch for {role}')
    verify_trajectory_chain(tracks, snapshot['joints'])
    if observed is not None:
        verify_snapshot(snapshot, read_json(observed))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    export = sub.add_parser('build')
    export.add_argument('run', type=Path)
    export.add_argument('bundle', type=Path)
    check = sub.add_parser('validate')
    check.add_argument('bundle', type=Path)
    check.add_argument('--observed', type=Path)
    args = parser.parse_args()
    try:
        if args.command == 'build':
            build(args.run, args.bundle)
            validate(args.bundle)
        else:
            validate(args.bundle, args.observed)
    except (KeyError, OSError, ValueError) as error:
        parser.exit(1, f'Invalid GREEN-1 bundle or snapshot: {error}\n')
    print('GREEN-1 offline checks passed.')


if __name__ == '__main__':
    main()
