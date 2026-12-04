"""Recover a preserved pre-motion return rejection after verified bin containment."""
import json
import math
import time

from action_msgs.srv import CancelGoal

import evaluate as e

w = e.w


def main():
    e.os.environ.update(e.OPTIONS)
    e.os.environ['SORTING_FRESH_RESET_TRANSPORT'] = '1'
    e.pilot.log = e.log
    current = e.state()
    next_number = current['next_trial']
    number = next_number - 1
    reason = 'Transit failed validation: Timed path exceeds checked velocity or acceleration limits'
    w.require(current['stopped'] == reason and not current['in_progress']
              and current['automatic_recoveries'] < e.MAX_RECOVERIES,
              'No authorized pre-motion return recovery matches the journal')
    samples = e.sequence()
    previous = e.read_result(number)
    record = json.loads((e.RUN / f'trial_{number:02}.json').read_text())
    stages = {stage['stage']: stage for stage in record['stages']}
    drop = record['drop']
    w.require(previous['outcome'] == 'ABORTED' and previous['physical_outcome'] == 'SUCCESS'
              and drop['contained'] and drop['settled'] and stages['open for drop']['success']
              and '40 mm staged retreat' not in stages and 'OMPL return' not in stages,
              'The recorded stop was not a verified drop followed by a pre-motion return rejection')
    identity = previous['identity']
    ledger = e.pilot.IdentityLedger(e.LEDGER)
    item = ledger._load()['instances'][identity]
    w.require(item['state']=='active' and item['sample']==number and
              not item.get('unresolved_remove') and not item.get('unresolved_spawn'),
              'Released cylinder has an outstanding scene request')
    watch = e.pilot.MemoryWatch(e.RUN / f'return_recovery_{number:02}.memory.jsonl',
                                 lambda: 'post-drop return recovery', rss_ceiling_mib=512)
    watch.start()
    e.init_ros()
    node = w.PlanNode()
    node.memory_watch = watch
    gz = e.pilot.GazeboNode()
    cycle = None
    monitor = None
    try:
        guard = e.verify_runtime(node)
        w.require(guard.path.name == previous['guard_session'], 'Unexpected recovery session')
        monitor = e.pilot.FeedbackMonitor(lambda _: None, lambda: 'post-drop recovery boundary',
                                           e.RUN / f'return_recovery_{number:02}.feedback.jsonl')
        monitor.wait_initial()
        snap = monitor.snapshot()
        w.require(all(time.monotonic()-snap.get(key,0) <= 1. for key in ('arm_stamp','joint_stamp','gripper_stamp'))
                  and all(e.pilot.finite_slow(snap.get(key)) for key in
                          ('joint_velocity','command_velocity','measured_velocity')),
                  'No fresh evidence of a stationary hold after release')
        scene = node.scene()
        arm, grip = w.OneCycle.joints(scene)
        w.require(not scene.robot_state.attached_collision_objects and max(abs(grip)) <= .002
                  and max(abs(arm - stages['free-space carry']['endpoint_target_rad'])) <= .002,
                  'The arm or gripper differs from its checked post-release state')
        w.require(all(w.controller_states(node).get(name)=='active' for name in w.CONTROLLERS),
                  'Controller inactive during post-drop recovery')
        for controller in ('arm_controller', 'gripper_controller'):
            reply = node.call(CancelGoal, f'/{controller}/follow_joint_trajectory/_action/cancel_goal',
                              CancelGoal.Request(), timeout=4.)
            w.require(not reply.goals_canceling and reply.return_code in (0,2),
                      'Unexpected active goal at recovery boundary')
        fixtures = [spec for spec in w.objects(w.load()) if not spec.cylinder]
        fixed = {spec.name for spec in fixtures}
        backend = e.pilot.Backend(node, gz, fresh_readback=True)
        for names in (backend.gazebo_names(), backend.moveit_names()):
            w.require({name for name in names if name.startswith('sorting_cylinder')} == {identity},
                      'Recovery cylinder identity differs between scenes')
        poses = w.read_poses(gz, fixed | {identity}, settle_seconds=1.)
        objects = {obj.id: obj for obj in scene.world.collision_objects}
        for spec in fixtures:
            w.verify_pose(spec.name, poses[spec.name], spec.xyz, spec.yaw)
            w.verify_pose(spec.name, objects[spec.name].pose, spec.xyz, spec.yaw)
        measured = poses[identity]
        pose = objects[identity].pose
        w.require(math.dist(w.xyz(measured), drop['final_xyz_m']) <= .0001
                  and math.dist(w.xyz(measured), w.xyz(pose)) <= .0001
                  and abs(sum(a*b for a,b in zip(w.quaternion(measured), drop['final_quaternion_xyzw']))) > .999999
                  and abs(sum(a*b for a,b in zip(w.quaternion(measured), w.quaternion(pose)))) > .999999,
                  'The settled released pose changed or the scenes disagree')
        monitor.close()
        monitor = None
        guard.check()
        watch.check()
        current.update(in_progress='return_recovery', automatic_recoveries=current['automatic_recoveries']+1)
        e.pilot.atomic(e.PROGRESS, current)
        e.log({'event':'return_recovery_reserved', 'trial':number, 'count':current['automatic_recoveries']})
        cycle = e.pilot.PilotCycle.__new__(e.pilot.PilotCycle)
        cycle.node, cycle.gz, cycle.cylinder_id = node, gz, identity
        cycle.output = e.RUN / f'return_recovery_{number:02}.json'
        cycle.specs, cycle.models, cycle.fixture_ids = fixtures, poses, fixed
        cycle.fixed = {name: poses[name] for name in fixed}
        cycle.preview = w.drop.Preview(node, cylinder_id=identity, distance=False)
        cycle.trace = w.PoseTrace(gz, fixed, cylinder_id=identity)
        cycle.record = {'stages': [], 'tracking_trips': [], 'cylinder_identity': identity}
        cycle.arm_hold = cycle.feedback_error = cycle.arm_latest = cycle.carry_watch = None
        cycle.held_xy_guard = cycle.held_gripper_target = None
        cycle.executing = False
        cycle.phase = 'post-drop recovery'
        cycle.sample_index = number-1
        cycle.pilot_next_sample = next_number if next_number <= len(samples) else None
        cycle.pilot_next_pick = samples[next_number-1] if cycle.pilot_next_sample else None
        cycle.execution_distances = False
        cycle.feedback = e.pilot.FeedbackMonitor(cycle.arm_state, lambda:cycle.phase,
                                                  e.RUN / f'return_recovery_active_{number:02}.jsonl')
        cycle.feedback.wait_initial()
        deadline = time.monotonic()+5.
        while not cycle.trace.samples and time.monotonic()<deadline:
            time.sleep(.05)
        watch.phase = lambda:cycle.phase
        e.batch.recover(cycle)
        watch.check()
        guard.check()
        following = cycle.record.get('next_sample')
        w.require(cycle.record.get('reset_complete') and (following or not cycle.pilot_next_sample),
                  'Recovery return or scene reset was unverified')
        e.log({'event':'return_recovery_complete', 'trial':number, 'next_trial':next_number})
        current.update(in_progress=None, stopped=None, current_identity=following['identity'] if following else None)
        e.pilot.atomic(e.PROGRESS, current)
    except BaseException as error:
        if current.get('in_progress') == 'return_recovery':
            failure = str(error) or type(error).__name__
            if cycle is not None:
                cycle.record.update(complete=False, stop_reason=failure)
            current.update(in_progress=None, stopped=f'Recovery {current["automatic_recoveries"]} stopped: {failure}')
            e.pilot.atomic(e.PROGRESS, current)
            e.log({'event':'return_recovery_failed', 'trial':number,
                   'count':current['automatic_recoveries'], 'reason':failure})
        raise
    finally:
        if monitor is not None:
            monitor.close()
        if cycle is not None:
            cycle.save()
            if hasattr(cycle, 'trace'):
                cycle.trace.close()
            if hasattr(cycle, 'feedback'):
                cycle.feedback.close()
        node.destroy_node()
        w.rclpy.shutdown()
        watch.close()


if __name__ == '__main__':
    main()
