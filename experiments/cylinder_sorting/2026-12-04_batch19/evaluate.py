"""Run the frozen Batch 19 manifest with one guarded ROS process per trial."""
import argparse
from collections import Counter
import csv
import fcntl
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
MANIFEST = HERE.parent / '2026-12-04_batch18e_continuation' / 'batch19_samples.csv'
RUN = ROOT / 'log' / 'batch19'
sys.path.insert(0, str(HERE.parent / '2026-12-03_batch17e'))
import pilot
import restart_recovery

w = pilot.w
batch = pilot.batch
OPTIONS = {
    'SORTING_LIFT_TIMING': 'quarter', 'SORTING_DESCENT_SCALE': '.75',
    'SORTING_FREE_ACCELERATION': '.60', 'SORTING_FREE_SCALE': '1',
    'SORTING_CARRY_SCALE': '1', 'SORTING_RETURN_SCALE': '1',
    'SORTING_PLANNING_DISTANCES': '0', 'SORTING_EXECUTION_DISTANCES': '0',
    'SORTING_PREPARED_CARRY': '1', 'SORTING_FRESH_RESET_READBACK': '1',
    'SORTING_PICKUP_PLANNER': 'improved', 'OPENBLAS_NUM_THREADS': '1',
}
PROGRESS = RUN / 'progress.json'
LEDGER = RUN / 'identities.json'
MAX_RECOVERIES = 4


def sequence():
    committed = subprocess.check_output(['git', 'show', f'230a1bd:{MANIFEST.relative_to(ROOT)}'], cwd=ROOT)
    w.require(MANIFEST.read_bytes() == committed, 'Frozen manifest differs from qualified commit')
    from sorting_sampler import Sample
    with MANIFEST.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    w.require([int(row['trial']) for row in rows] == list(range(1, 21)) and
              Counter(row['colour'] for row in rows) == {'red': 7, 'green': 7, 'blue': 6},
              'Frozen trial count, order or colours are invalid')
    baskets = w.load()['baskets']
    return tuple(Sample(float(row['x_m']), float(row['y_m']), float(row['z_m']),
                        row['colour'], tuple(baskets[row['colour']])) for row in rows)


def read_result(number):
    return json.loads((RUN / f'result_{number:02}.json').read_text())


def state():
    return json.loads(PROGRESS.read_text())


def log(event):
    with (RUN / 'events.jsonl').open('a') as stream:
        stream.write(json.dumps({'wall_unix_s': time.time(), **event}, allow_nan=False) + '\n')
        stream.flush()
        os.fsync(stream.fileno())


def init_ros():
    w.rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])


def verify_runtime(node, *, joint_axis_audit=None):
    from rcl_interfaces.srv import GetParameters
    guard = None
    if joint_axis_audit is None:
        profile = w.read_profile(node)
    else:
        guard = w.attach_active(ROOT, 'provisional_actuators')
        w.require((guard.path/'stationary-clock-study').is_file(),
                  'Audited joint-axis retry requires a stationary-only managed session')

        def check():
            guard.check()
            node.memory_watch.check()

        with joint_axis_audit.open('x', buffering=1) as stream:
            def audit(row):
                print(json.dumps(row, allow_nan=False), file=stream)

            profile = w.read_profile(node, audit=audit, check=check)
    w.require(profile == 'provisional_actuators' and node.performance_profile == 'velocity-1',
              'Active mass, actuator or velocity profile differs from the frozen profile')
    if guard is None:
        guard = w.attach_active(ROOT, 'provisional_actuators')
    guard.check()
    node.actuator_guard = guard
    node.actuator_guard_required = True
    server = guard.path.parents[1] / f'{guard.path.name}-gazebo-server.log'
    lines = server.read_text().splitlines()
    gains = [float(match[1]) for line in lines
             if (match := re.search(r'position_proportional_gain has been set to:\s*(\d+\.\d+)', line))]
    w.require(gains == [0.2] and any('controller update period (0.01 s)' in line
              and 'simulation period (0.001 s)' in line for line in lines),
              'Gazebo startup gain or physics-period evidence differs from the frozen profile')
    request = GetParameters.Request(names=['update_rate'])
    result = node.call(GetParameters, '/controller_manager/get_parameters', request)
    w.require(len(result.values) == 1 and result.values[0].integer_value == 100,
              'Controller manager is outside the frozen 100 Hz setting')
    return guard


def setup(samples):
    w.require(not PROGRESS.exists() and not LEDGER.exists(), 'Existing setup requires reconciliation')
    watch = pilot.MemoryWatch(RUN / 'setup.memory.jsonl', lambda: 'Batch 19 setup', rss_ceiling_mib=512)
    watch.start()
    try:
        init_ros()
        node = w.PlanNode()
        try:
            guard = verify_runtime(node)
            backend = pilot.Backend(node, pilot.GazeboNode(), fresh_readback=True)
            world = backend.gazebo_names()
            w.require(world <= {'robotic_arm', 'ground_plane'} and not backend.moveit_names(),
                      'Expected the fresh, empty guarded world at setup')
            packages = subprocess.run(['dpkg-query','-W','-f=${Package} ${Version}\n',
                                       'ros-lyrical-gz-ros2-control','ros-lyrical-gz-sim-vendor'],
                                      capture_output=True, text=True, check=False).stdout.splitlines()
            pilot.atomic(RUN / 'configuration.json', {
                'revision': subprocess.check_output(['git','rev-parse','HEAD'], text=True).strip(),
                'seed': 20261208, 'guard_session': guard.path.name, 'gain': .2,
                'controller_hz': 100, 'physics_step_s': .001, 'actuator_profile': 'provisional',
                'performance_profile': 'velocity-1', 'mass_profile': 'realistic',
                'packages': packages, 'environment': OPTIONS, 'memory': pilot.snapshot(),
            })
        finally:
            node.destroy_node()
            w.rclpy.shutdown()
        ledger = pilot.IdentityLedger(LEDGER)
        identity = ledger.reserve(1)
        ledger.update(identity, state='spawn_pending')
        pilot.atomic(PROGRESS, {'next_trial': 1, 'current_identity': identity,
                                'automatic_recoveries': 0, 'in_progress': 'setup', 'stopped': None})
        restart_recovery.HERE = RUN
        restart_recovery.restore_and_return(identity, watch, samples[0])
        ledger.update(identity, state='active', unresolved_spawn=False)
        pilot.atomic(PROGRESS, {**state(), 'in_progress': None})
    finally:
        watch.close()


def trial(number, samples):
    current = state()
    w.require(not current['in_progress'] and not current['stopped'] and
              current['next_trial'] == number, 'Trial admission does not match durable progress')
    identity = current['current_identity']
    output = RUN / f'trial_{number:02}.json'
    outcome, physical, reason, recovery = 'ABORTED', 'UNKNOWN', None, None
    result = RUN / f'result_{number:02}.json'
    w.require(not output.exists() and not result.exists(), 'Trial evidence exists, refusing replay')
    watch = pilot.MemoryWatch(RUN / f'trial_{number:02}.memory.jsonl',
                              lambda: 'Batch 19 preflight', rss_ceiling_mib=512)
    watch.start()
    init_ros()
    node = w.PlanNode()
    node.memory_watch = watch
    feedback = None
    cycle = None
    admitted = False
    started = time.time()
    guard = None
    try:
        guard = verify_runtime(node)
        w.require(guard.path.name == current.get('guard_session', json.loads((RUN / 'configuration.json').read_text())['guard_session']),
                  'Unexpected simulator session')
        item = pilot.IdentityLedger(LEDGER)._load()['instances'][identity]
        w.require(item['sample'] == number and item['state'] == 'active' and
                  not item.get('unresolved_spawn') and not item.get('unresolved_remove'),
                  'Trial identity differs from the schedule or has unresolved scene operations')
        backend = pilot.Backend(node, pilot.GazeboNode(), fresh_readback=True)
        feedback = pilot.FeedbackMonitor(lambda _: None, lambda: 'Batch 19 preflight',
                                          RUN / f'preflight_{number:02}.jsonl')
        pilot.preflight(node, backend, feedback, identity, allow_cancel_check=True)
        pilot.verify_spec(backend, pilot.mk_spec(samples[number-1], identity))
        feedback.close()
        feedback = None
        watch.check()
        guard.check()
        current['in_progress'] = number
        pilot.atomic(PROGRESS, current)
        admitted = True
        cycle = pilot.PilotCycle(node, pilot.GazeboNode(), output, w.load(), number-1,
                                 cylinder_id=identity, samples=samples)
        cycle.pilot_next_sample = number+1 if number < len(samples) else None
        cycle.pilot_next_pick = samples[number] if number < len(samples) else None
        watch.phase = lambda: cycle.phase
        cycle.record.update(sample_index=number, cylinder_identity=identity, guard_session=guard.path.name,
                            actual_pick_xyz_m=w.xyz(cycle.models[identity]))
        cycle.run()
        w.require(cycle.record.get('complete') and cycle.record.get('reset_complete'),
                  'Cycle returned without verified reset')
        guard.check()
        watch.check()
        outcome = 'SUCCESS'
    except BaseException as error:
        reason = str(error) or type(error).__name__
        kind = batch.classify(error) if admitted else None
        outcome = kind or 'ABORTED'
        if cycle is not None:
            cycle.record['stop_reason'] = reason
            cycle.save()
        try:
            watch.check()
            if guard:
                guard.check()
        except RuntimeError as safety:
            reason += f'; {safety}'
            kind = None
        if (cycle is not None and kind and current['automatic_recoveries'] < MAX_RECOVERIES):
            current['automatic_recoveries'] += 1
            pilot.atomic(PROGRESS, current)
            try:
                recovery = batch.recover(cycle)
                guard.check()
                watch.check()
            except BaseException as failure:
                reason += f'; automatic recovery stopped: {failure}'
                current['stopped'] = reason
        else:
            current['stopped'] = reason
    finally:
        if feedback is not None:
            feedback.close()
        if cycle is not None:
            cycle.save()
            cycle.close()
        node.destroy_node()
        w.rclpy.shutdown()
        watch.close()
    if admitted:
        record = cycle.record if cycle else {}
        drop = record.get('drop', {})
        if drop.get('contained') and drop.get('settled'):
            physical = 'SUCCESS'
        elif outcome == 'FAILED':
            physical = 'FAILED'
        row = {'trial': number, 'outcome': outcome, 'physical_outcome': physical, 'reason': reason,
               'identity': identity, 'recovery': recovery, 'guard_session': guard.path.name,
               'recovery_count': current['automatic_recoveries'],
               'started_wall_unix_s': started, 'finished_wall_unix_s': time.time()}
        pilot.atomic(result, row)
        following = record.get('next_sample')
        current.update(next_trial=number+1, in_progress=None,
                       current_identity=following['identity'] if following else None)
        if number < len(samples) and not following and not current['stopped']:
            current['stopped'] = 'Next unique identity was not verified'
        print(f"Trial {number}: {outcome}, physical {physical}, {reason or 'cycle and reset verified'}", flush=True)
    pilot.atomic(PROGRESS, current)
    w.require(not current['stopped'], current['stopped'])


def supervise():
    with (RUN / 'supervisor.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if not PROGRESS.exists():
            subprocess.run([sys.executable, '-u', __file__, 'setup'], check=True)
        while state()['next_trial'] <= 20:
            current = state()
            w.require(not current['stopped'] and not current['in_progress'],
                      f'Batch held at saved boundary: {current}')
            number = current['next_trial']
            result = subprocess.run([sys.executable, '-u', __file__, 'trial', str(number)])
            if result.returncode:
                stopped = state()
                if (str(stopped.get('stopped')).startswith('Spawn or MoveIt add was unconfirmed')
                        and stopped['next_trial'] == number+1
                        and stopped['automatic_recoveries'] < MAX_RECOVERIES):
                    subprocess.run([sys.executable, '-u', str(HERE / 'recover_restart.py')], check=True)
                else:
                    result.check_returncode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('setup', 'trial', 'run'))
    parser.add_argument('number', nargs='?', type=int)
    args = parser.parse_args()
    os.environ.update(OPTIONS)
    if PROGRESS.exists() and state().get('fresh_reset_transactions'):
        os.environ['SORTING_FRESH_RESET_TRANSPORT'] = '1'
    else:
        os.environ.pop('SORTING_FRESH_RESET_TRANSPORT', None)
    RUN.mkdir(parents=True, exist_ok=True)
    pilot.log = log
    samples = sequence()
    if args.action == 'setup':
        setup(samples)
    elif args.action == 'trial':
        w.require(args.number is not None and 1 <= args.number <= 20, 'Invalid trial number')
        trial(args.number, samples)
    else:
        supervise()


if __name__ == '__main__':
    main()
