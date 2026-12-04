"""Finish the interrupted Batch 18E carry from a verified stationary lifted grasp."""
import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import time

import numpy as np
from action_msgs.srv import CancelGoal
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory

from qualify import FeedbackMonitor, MemoryWatch, Node, pilot, rclpy, w


def resume(directory):
    record = json.loads((directory / 'qualification.json').read_text())
    w.require(record['stop_reason'] == "'reason'" and not record['complete']
              and record['stages'][-1]['stage'] == 'extra 20 mm lift'
              and record['stages'][-1]['success'] and not record['tracking_trips'],
              'Recorded interruption is not the expected post-lift software exception')
    last = closure_end = None
    with (directory / 'qualification.trace.jsonl').open() as stream:
        for line in stream:
            sample = json.loads(line)
            if sample.get('event') == 'controller_feedback' and sample.get('stage') == 'extra 20 mm lift':
                last = sample
            if sample.get('event') == 'controller_end' and sample.get('stage') == 'closure':
                closure_end = sample['wall_monotonic_s']
    w.require(last is not None and closure_end is not None, 'Required lift or closure trace missing')
    path = deserialize_message((directory / 'qualification.candidates/fast_07.trajectory_09.cdr').read_bytes(),
                               JointTrajectory)
    w.require(abs(w.p.time_seconds(path.points[-1])-record['planned_release']['carry_duration_s']) < 1e-6,
              'The prepared route does not match the previous cycle')
    output = directory / 'resumed.json'
    with output.open('x') as stream:
        stream.write('{}\n')
    watch = MemoryWatch(directory / 'resumed.memory.jsonl', lambda:'held preflight', rss_ceiling_mib=512)
    watch.start()
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node = w.PlanNode()
    node.memory_watch = watch
    cycle = pilot.PilotCycle.__new__(pilot.PilotCycle)
    cycle.node, cycle.gz, cycle.output = node, Node(), output
    cycle.record = record
    cycle.phase = 'verify stationary lifted grasp'
    watch.phase = lambda: cycle.phase
    feedback = trace = None
    began = time.monotonic()
    try:
        w.require(w.read_profile(node) == 'provisional_actuators' and node.performance_profile == 'reference',
                  'Wrong active profile during continuation')
        node.actuator_guard = w.attach_active(w.ROOT, 'provisional_actuators')
        node.actuator_guard_required = True
        w.require(node.actuator_guard.path.name == record['guard_session'], 'The original held simulation changed')
        identity = cycle.cylinder_id = record['cylinder_identity']
        cycle.specs = w.objects(w.load(), pilot.samples()[1].x, pilot.samples()[1].y, pilot.samples()[1].color)
        cycle.specs[-1] = replace(cycle.specs[-1], name=identity)
        cycle.pick = cycle.specs[-1]
        cycle.destination = next(s for s in cycle.specs if s.floor_z_m is not None and s.color == cycle.pick.color)
        cycle.sample_index = 13
        cycle.pilot_next_sample = cycle.pilot_next_pick = None
        cycle.fixture_ids = {s.name for s in cycle.specs if not s.cylinder}
        cycle.models = w.read_poses(cycle.gz, cycle.fixture_ids | {identity})
        cycle.fixed = {name: cycle.models[name] for name in cycle.fixture_ids}
        cycle.preview = w.drop.Preview(node, cylinder_id=identity)
        scene = node.scene()
        cycle.fixtures = [o for o in scene.world.collision_objects if o.id in cycle.fixture_ids and o.id != w.c.TABLE]
        controls = w.controller_states(node)
        w.require(all(controls.get(name) == 'active' for name in w.CONTROLLERS)
                  and not scene.robot_state.attached_collision_objects, 'Unexpected controller or shared attachment state')
        world = {o.id: o.pose for o in scene.world.collision_objects}
        for spec in cycle.specs:
            if not spec.cylinder:
                w.verify_pose(spec.name, cycle.models[spec.name], spec.xyz, spec.yaw)
                w.verify_pose(spec.name, world[spec.name], spec.xyz, spec.yaw)
        cycle.arm_hold = cycle.feedback_error = cycle.arm_latest = cycle.carry_watch = cycle.held_xy_guard = None
        cycle.executing = False
        cycle.grasp_axis = np.array(json.loads(
            (directory / 'qualification.candidates/fast_07.grasp.json').read_text())['axis'])
        closed = next(stage for stage in record['stages'] if stage['stage'] == 'closure')
        cycle.held_gripper_target = np.array(closed['endpoint_target_rad'])
        cycle.feedback = feedback = FeedbackMonitor(cycle.arm_state, lambda:cycle.phase, directory/'resume.feedback.jsonl')
        feedback.wait_initial()
        cycle.trace = trace = w.PoseTrace(cycle.gz, cycle.fixture_ids, cylinder_id=identity)
        cycle.wait_cancel_stationary()
        for controller in ('arm_controller', 'gripper_controller'):
            reply = node.call(CancelGoal, f'/{controller}/follow_joint_trajectory/_action/cancel_goal', CancelGoal.Request())
            w.require(not reply.goals_canceling and reply.return_code in (0, 2), 'Unexpected active controller goal')
        _, held = cycle.check_pose_feed()
        arm, grip = cycle.joints(node.scene())
        w.require(max(abs(arm - record['stages'][-1]['endpoint_target_rad'])) <= .002
                  and max(abs(grip-cycle.held_gripper_target)) <= .01, 'Measured lifted joints differ from the checked endpoint')
        w.require(math.dist(w.xyz(held), last['cylinder_xyz_m']) <= .0005
                  and abs(np.dot(w.quaternion(held), last['cylinder_quaternion'])) > math.cos(.01),
                  'Held cylinder moved since the completed lift')
        cycle.prepared = {'path': path}
        cycle.closure_completed_monotonic = closure_end
        record['resumed_after_record_error'] = {'reason': record.pop('stop_reason'), 'start_xyz_m': w.xyz(held)}
        node.cycle_timings = record.setdefault('service_and_planner_timings', {})
        cycle.run_after_lift(node.scene(), held)
    except BaseException as error:
        record['resume_error'] = str(error)
        raise
    finally:
        record['resume_wall_s'] = time.monotonic()-began
        cycle.save()
        if trace:
            trace.close()
        if feedback:
            feedback.close()
        node.destroy_node()
        rclpy.shutdown()
        watch.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    resume(parser.parse_args().directory)
