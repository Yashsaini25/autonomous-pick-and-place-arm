"""Reconstruct the Trial 9 return in an isolated, plan-only MoveIt domain."""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import sys
import tarfile
import time

import numpy as np
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rcl_interfaces.msg import Parameter, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from sensor_msgs.msg import JointState
from rclpy.serialization import deserialize_message, serialize_message

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '2026-12-01_batch16'))
import one_cycle as w
from memory_watch import MemoryWatch


def first_timing_excess(path, vmax=.5, amax=1.):
    """Locate the first sample tested by the frozen replay timing check."""
    poly = np.polynomial.polynomial
    for index, (dt, coefficients) in enumerate(w.p.interpolation_segments(path)):
        speed = poly.polyder(coefficients) / dt
        accel = poly.polyder(speed) / dt
        for u in np.linspace(0, 1, max(4, np.ceil(dt / .02).astype(int)) + 1):
            v = poly.polyval(u, speed)
            a = poly.polyval(u, accel)
            if max(abs(v)) > vmax or max(abs(a)) > amax:
                return {'segment': index, 'segment_duration_s': dt, 'fraction': u,
                        'time_s': w.p.time_seconds(path.points[index]) + u*dt,
                        'q_rad': poly.polyval(u, coefficients).tolist(),
                        'velocity_rad_s': v.tolist(), 'acceleration_rad_s2': a.tolist()}
    return None


def reconstruct():
    archive = HERE.parent / '2026-12-04_batch19' / 'evidence.tar.gz'
    with tarfile.open(archive) as evidence:
        scene = deserialize_message(
            evidence.extractfile('run/trial_09.candidates/fast_01.scene.cdr').read(), PlanningScene)
        trial = json.load(evidence.extractfile('run/trial_09.json'))
        status = evidence.extractfile('run/final_status.log').read().decode().splitlines()
    def joints(label):
        return json.loads(next(line.removeprefix(label) for line in status if line.startswith(label)))
    arm = [joints('Arm joints ')[name] for name in w.p.ARM]
    gripper = joints('Gripper joints ')
    scene.robot_state = w.p.state_at(scene.robot_state, arm, gripper)
    scene.robot_state.joint_state.velocity = [0.] * len(scene.robot_state.joint_state.name)
    scene.robot_state.joint_state.effort = []
    scene.robot_state.joint_state.header.stamp.sec = 0
    scene.robot_state.joint_state.header.stamp.nanosec = 0
    cylinder = next(obj for obj in scene.world.collision_objects if obj.id == trial['cylinder_identity'])
    pos, quat = trial['drop']['final_xyz_m'], trial['drop']['final_quaternion_xyzw']
    cylinder.pose.position.x, cylinder.pose.position.y, cylinder.pose.position.z = pos
    (cylinder.pose.orientation.x, cylinder.pose.orientation.y,
     cylinder.pose.orientation.z, cylinder.pose.orientation.w) = quat
    return scene, cylinder, arm, gripper


def run(directory, repeats):
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Expected the isolated diagnostic domain 83')
    directory.mkdir()
    results = {'evidence': 'Reconstruction, not the original rejected MoveIt results', 'plans': []}
    watch = MemoryWatch(directory / 'memory.jsonl', lambda: 'return reconstruction', rss_ceiling_mib=512)
    w.rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])

    class CaptureNode(w.PlanNode):
        def action(self, action_type, name, goal, timeout=60.):
            response = super().action(action_type, name, goal, timeout)
            result = response.result
            path = result.planned_trajectory.joint_trajectory
            index = len(results['plans']) + 1
            (directory / f'request_{index:02}.cdr').write_bytes(serialize_message(goal))
            row = {'index': index, 'phase': phase, 'moveit_code': result.error_code.val,
                   'points': len(path.points)}
            results['plans'].append(row)
            if path.joint_names == w.p.ARM and path.points:
                (directory / f'plan_{index:02}.cdr').write_bytes(serialize_message(path))
                row.update(first_timing_excess=first_timing_excess(path),
                           original_peaks=w.p.motion_peaks(path),
                           first_point_rad=list(path.points[0].positions))
            return response

    node = CaptureNode()
    if watch:
        watch.start()
        node.memory_watch = watch
    phase = 'frozen'
    try:
        names = node.get_node_names()
        w.require('controller_manager' not in names, 'A controller manager is present in the diagnostic domain')
        def parameter(name):
            return node.call(GetParameters, '/move_group/get_parameters',
                             GetParameters.Request(names=[name])).values[0]
        execution = parameter('allow_trajectory_execution')
        w.require(execution.type == 1 and not execution.bool_value, 'Execution must be explicitly disabled')
        if parameter('use_sim_time').bool_value:
            reply = node.call(SetParameters, '/move_group/set_parameters', SetParameters.Request(parameters=[
                Parameter(name='use_sim_time', value=ParameterValue(type=1, bool_value=False))]))
            w.require(reply.results[0].successful, 'Could not set diagnostic-only wall clock')
        scene, cylinder, arm, grip = reconstruct()
        model, kin = w.p.held.load_models(node.call, scene.robot_state)
        origin, axis, *_ = kin.fk(arm)
        knots = [arm]
        for z in np.linspace(.0005,.040,80):
            target = origin + [0.,0.,z]
            q = kin.solve(target,axis,knots[-1],100)
            w.require(np.linalg.norm(kin.fk(q)[0]-target) <= .00015
                      and max(abs(q-knots[-1])) <= .04, 'Reconstructed retreat IK failed')
            knots.append(q)
        risen = deepcopy(scene)
        risen.robot_state = w.p.state_at(scene.robot_state, knots[-1])
        results.update(measured_hold_arm_rad=arm, measured_hold_gripper_rad=grip,
                       reconstructed_risen_start_arm_rad=list(knots[-1]),
                       private_scene_objects=[obj.id for obj in scene.world.collision_objects])
        (directory/'release_scene.cdr').write_bytes(serialize_message(scene))
        (directory/'risen_scene.cdr').write_bytes(serialize_message(risen))
        retreat = w.p.timed_path(knots, w.p.ARM, 11.)
        (directory/'retreat.cdr').write_bytes(serialize_message(retreat))
        reply = node.call(ApplyPlanningScene, '/apply_planning_scene', ApplyPlanningScene.Request(scene=scene))
        w.require(reply.success, 'Isolated scene reconstruction was rejected')
        local = w.drop.ContactCheck(w.p.local_scene(scene, model), distance=False)
        def inspect_retreat(q):
            w.require(np.linalg.norm(kin.fk(q)[0][:2]-origin[:2]) <= .0002, 'Retreat alignment exceeded')
            local(w.p.state_at(scene.robot_state,q))
        results['retreat_check_samples'] = w.p.replay(retreat, inspect_retreat, .50, 1.)
        target = np.asarray(w.c.reset.INITIAL)
        inspect = lambda q: local(w.p.state_at(risen.robot_state,q))
        publisher = node.create_publisher(JointState, '/joint_states', 10)
        joints = deepcopy(risen.robot_state.joint_state)
        def publish():
            joints.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(joints)
        node.create_timer(.05, publish)
        warmup = time.monotonic() + .5
        while time.monotonic() < warmup:
            w.rclpy.spin_once(node, timeout_sec=.05)

        results['frozen_attempts'] = []
        for index in range(repeats):
            phase = f'frozen_{index+1:02}'
            try:
                path,count = w.p.plan_transit(node, risen, cylinder, target, inspect, max_attempts=1)
                frozen = {'raw_validated_samples': count}
                start_error = max(abs(np.asarray(path.points[0].positions)-knots[-1]))
                w.require(start_error <= .002, 'Reconstructed return starts outside execution tolerance')
                path = deepcopy(path)
                path.points[-1].velocities = [0.] * len(path.points[-1].velocities)
                path, scale, peaks = w.scaled_timing(path, .30, .60, requested=.1)
                for q in np.linspace(knots[-1], path.points[0].positions, 7):
                    inspect(q)
                frozen.update(execution_start_error_rad=start_error, execution_peaks=peaks,
                              execution_validated_samples=w.p.replay(path, inspect, .30, .60,
                                                                     .02*min(1., scale)))
                (directory / f'validated_{index+1:02}.cdr').write_bytes(serialize_message(path))
            except RuntimeError as error:
                frozen = {'rejection':str(error)}
            results['frozen_attempts'].append(frozen)
        return results
    finally:
        (directory/'result.json').write_text(json.dumps(results, indent=2, allow_nan=False)+'\n')
        node.destroy_node()
        w.rclpy.shutdown()
        if watch:
            watch.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--repeats', type=int, choices=range(1,9), default=8)
    args = parser.parse_args()
    print(json.dumps(run(args.directory, args.repeats), indent=2))
