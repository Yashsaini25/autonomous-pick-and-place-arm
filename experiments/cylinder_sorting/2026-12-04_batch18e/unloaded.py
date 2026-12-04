"""Run bounded collision-checked outbound/return motions on the guarded empty simulator."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from robot_arm_control.actuator_profile import VELOCITIES
from robot_arm_control.planning_ground import ground_object

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '2026-12-01_batch16'))
from freshness import FeedbackMonitor, finite_slow
from memory_watch import MemoryWatch
import one_cycle as w


def run(output, expected, travel=.40):
    if not .10 <= travel <= 1.15:
        raise ValueError("Unloaded test travel must be within 0.10–1.15 rad")
    with output.open('x') as stream:
        stream.write('{}\n')
    data = {'profile': expected, 'travel_rad': travel, 'complete': False, 'stages': []}

    def save():
        output.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')

    watch = MemoryWatch(output.with_suffix('.memory.jsonl'), lambda: 'unloaded velocity qualification',
                        rss_ceiling_mib=512)
    watch.start()
    rclpy.init(args=['--ros-args', '--disable-rosout-logs'])
    node = w.PlanNode()
    node.memory_watch = watch
    feedback = client = handle = result = None
    try:
        w.require(w.read_profile(node) == 'provisional_actuators' and
                  node.performance_profile == expected, 'Wrong active simulation profile')
        guard = w.attach_active(w.ROOT, 'provisional_actuators')
        node.actuator_guard = guard
        node.actuator_guard_required = True
        feedback = FeedbackMonitor(lambda _: None, lambda: 'unloaded velocity qualification',
                                   output.with_suffix('.feedback.jsonl'))
        feedback.wait_initial()

        def stationary():
            snap = feedback.snapshot()
            w.require(all(time.monotonic()-snap.get(key, 0) < 1.
                          for key in ('arm_stamp', 'joint_stamp', 'gripper_stamp')), 'Stale preflight feedback')
            w.require(all(finite_slow(snap.get(key)) for key in
                          ('joint_velocity', 'command_velocity', 'measured_velocity')), 'Arm is moving')

        stationary()
        for controller in ('arm_controller', 'gripper_controller'):
            reply = node.call(CancelGoal, f'/{controller}/follow_joint_trajectory/_action/cancel_goal',
                              CancelGoal.Request())
            w.require(not reply.goals_canceling, 'An unexpected trajectory goal was active')
        scene = node.scene()
        w.require(not scene.world.collision_objects and not scene.robot_state.attached_collision_objects,
                  'Empty MoveIt scene required')
        states = w.controller_states(node)
        w.require(all(states.get(name) == 'active' for name in w.CONTROLLERS),
                  'Required controllers are not active')
        values = w.p.joint_values(scene.robot_state)
        arm = np.array([values[name] for name in w.p.ARM])
        w.require(max(abs(values[name]) for name in w.p.GRIPPER) < .002, 'Gripper is closed')
        model, _ = w.c.held.load_models(node.call, scene.robot_state)
        local = w.p.local_scene(scene, model)
        local.apply_collision_object(ground_object())
        target = arm.copy()
        target[0] += travel if arm[0] <= 0 else -travel

        def inspect(q):
            w.require(abs(q[0]) < 1.5708-math.radians(1.) and
                      w.p.clear(local, w.p.state_at(scene.robot_state, q)), 'Unloaded path collides or approaches joint limit')

        velocity = .30 * VELOCITIES[expected]
        client = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        w.require(client.wait_for_server(timeout_sec=4.), 'Arm action unavailable')
        for label, start, end in (('out', arm, target), ('return', target, arm)):
            stationary()
            current = w.p.joint_values(node.scene().robot_state)
            w.require(max(abs(np.array([current[n] for n in w.p.ARM]) - start)) <= .002,
                      'Measured start differs from checked trajectory')
            base = w.p.timed_path([start, end], w.p.ARM, 4.)
            path, scale, peaks = w.scaled_timing(base, velocity, .60, requested=.1)
            samples = w.p.replay(path, inspect, velocity, .60, .02 * min(1., scale))
            stage = {'stage': label, 'samples': 0, 'collision_samples': samples,
                     'command_s': w.p.time_seconds(path.points[-1]),
                     'command_peak_rad_s': peaks[0], 'command_peak_rad_s2': peaks[1],
                     'peak_error_rad': 0., 'peak_actual_rad_s': 0., 'peak_overshoot_rad': 0.}
            data['stages'].append(stage)
            first_sim = last_sim = None
            last_feedback = time.monotonic()

            def receive(message):
                nonlocal first_sim, last_sim, last_feedback
                sample = message.feedback
                if (list(sample.joint_names) != w.p.ARM or
                    any(len(seq) != 5 or not all(map(math.isfinite, seq)) for seq in
                        (sample.error.positions, sample.actual.positions, sample.actual.velocities))):
                    stage['feedback_error'] = 'Invalid action feedback'
                    return
                last_feedback = time.monotonic()
                stamp = sample.header.stamp.sec + sample.header.stamp.nanosec * 1e-9
                first_sim = stamp if first_sim is None else first_sim
                last_sim = stamp
                stage['samples'] += 1
                stage['peak_error_rad'] = max(stage['peak_error_rad'], max(map(abs, sample.error.positions)))
                stage['peak_actual_rad_s'] = max(stage['peak_actual_rad_s'], max(map(abs, sample.actual.velocities)))
                stage['peak_overshoot_rad'] = max(stage['peak_overshoot_rad'],
                    (sample.actual.positions[0] - end[0]) * math.copysign(1., end[0]-start[0]))

            goal = FollowJointTrajectory.Goal(trajectory=path)
            goal.path_tolerance = [JointTolerance(name=name, position=.02) for name in w.p.ARM]
            started = time.monotonic()
            sent = guard.submit(node, client, goal, receive)
            handle = sent.result()
            w.require(handle.accepted, 'Goal rejected')
            result = handle.get_result_async()
            while not result.done():
                rclpy.spin_once(node, timeout_sec=.02)
                guard.check()
                watch.check()
                w.require(time.monotonic() - started < 30. and time.monotonic() - last_feedback < 1.,
                          'Action timeout or stale feedback')
                w.require('feedback_error' not in stage and stage['peak_error_rad'] <= .02, 'Action feedback trip')
            stage['wall_s'] = time.monotonic() - started
            stage['feedback_sim_s'] = last_sim - first_sim if last_sim is not None else None
            reply = result.result()
            stage['controller_status'] = reply.status
            stage['controller_error_code'] = reply.result.error_code
            w.require(reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.error_code == 0 and
                      stage['samples'] > 0 and stage['peak_error_rad'] <= .02, 'Action did not pass')
            handle = result = None
            deadline = time.monotonic() + 4.
            stable_since = None
            while not (stable_since is not None and time.monotonic() - stable_since >= .5):
                snap = feedback.snapshot()
                current = snap['measured_position']
                if (time.monotonic()-snap['arm_stamp'] < 1. and
                    max(abs(np.asarray(current) - end)) <= .002 and finite_slow(snap['measured_velocity'])):
                    stable_since = time.monotonic() if stable_since is None else stable_since
                else:
                    stable_since = None
                guard.check()
                watch.check()
                w.require(time.monotonic() < deadline, 'Unloaded trajectory did not settle')
                time.sleep(.05)
            stage['settling_wall_s'] = time.monotonic() - started - stage['wall_s']
            save()
        data['complete'] = True
    except BaseException as error:
        data['error'] = str(error)
        if handle is not None and result is not None and not result.done():
            handle.cancel_goal_async()
        raise
    finally:
        save()
        if feedback is not None:
            feedback.close()
        if client is not None:
            client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        watch.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('profile', choices=VELOCITIES)
    parser.add_argument('--travel', type=float, default=.40, help='Joint-1 travel in radians')
    args = parser.parse_args()
    run(args.output, args.profile, args.travel)
