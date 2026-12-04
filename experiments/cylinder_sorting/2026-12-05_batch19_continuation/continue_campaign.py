"""Run the authorized stopped-host continuation without editing Batch 19 outcomes."""
import argparse
from copy import deepcopy
import fcntl
import json
from pathlib import Path
import subprocess
import sys
import tarfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '2026-12-04_batch19'))
import evaluate as e

w = e.w
ORIGINAL = HERE.parent / '2026-12-04_batch19' / 'evidence.tar.gz'
RUN = e.ROOT / 'log' / 'batch19-continuation'
e.RUN, e.PROGRESS, e.LEDGER = RUN, RUN/'progress.json', RUN/'identities.json'
e.MAX_RECOVERIES = 6
RETURN_STOP = 'Recovery 4 rejected the return plan before motion: Timed path exceeds checked velocity or acceleration limits'


def initialize(samples, diagnosis):
    with diagnosis.open() as stream:
        diagnostic = json.load(stream)
    w.require(any(attempt.get('execution_validated_samples') for attempt in diagnostic['frozen_attempts']),
              'No reconstructed return passed the frozen command envelope and collision checks')
    w.require(not e.PROGRESS.exists() and not e.LEDGER.exists(), 'Continuation initialization already journaled')
    with tarfile.open(ORIGINAL) as archive:
        current = json.load(archive.extractfile('run/progress.json'))
        prior = json.load(archive.extractfile('run/identities.json'))
        history = [json.load(archive.extractfile(f'run/result_{n:02}.json')) for n in range(1,10)]
    w.require(current['next_trial'] == 10 and current['automatic_recoveries'] == 4 and
              current['stopped'] == RETURN_STOP and current['in_progress'] is None and
              [row['trial'] for row in history] == list(range(1,10)),
              'Original stop, manifest boundary or recovery count differs from committed evidence')
    watch = e.pilot.MemoryWatch(RUN/'setup.memory.jsonl', lambda: 'operator restart preflight', rss_ceiling_mib=512)
    watch.start()
    try:
        e.init_ros()
        node = w.PlanNode()
        node.memory_watch = watch
        try:
            guard = e.verify_runtime(node)
            backend = e.pilot.Backend(node, e.pilot.GazeboNode(), fresh_readback=True)
            scene = node.scene()
            w.require(backend.gazebo_names() == {'robotic_arm', 'ground_plane'}
                      and not backend.moveit_names() and not scene.robot_state.attached_collision_objects,
                      'Expected an empty fresh runtime before reconstructing fixtures')
            w.require(all(w.controller_states(node).get(name)=='active' for name in w.CONTROLLERS),
                      'Expected the active frozen controllers at startup')
            arm, grip = w.OneCycle.joints(scene)
            w.require(max(abs(grip)) <= .002, 'Fresh runtime gripper is outside open tolerance')
            configuration = {'guard_session':guard.path.name,
                             'controller_hz':100, 'gain':.2, 'physics_step_s':.001,
                             'performance_profile':'velocity-1', 'mass_profile':'realistic',
                             'actuator_profile':'provisional',
                             'motion_implementation_revision':'ffdd5e5',
                             'operator_intervention':True, 'automatic_recovery_cap':6,
                             'automatic_recoveries_inherited':4,
                             'startup_arm_rad':arm.tolist(), 'startup_gripper_rad':grip.tolist(),
                             'startup_system':e.pilot.snapshot(),
                             'environment':{**e.OPTIONS, 'SORTING_FRESH_RESET_TRANSPORT':'1'}}
            guard.check()
        finally:
            node.destroy_node()
            w.rclpy.shutdown()
        previous = history[-1]['identity']
        item = prior['instances'][previous]
        w.require(item['sample']==9 and item['state']=='active', 'Prior identity ledger is inconsistent')
        ledger = e.pilot.IdentityLedger(e.LEDGER)
        ledger._write(deepcopy(prior))
        ledger.update(previous, state='retired', superseded_after_stopped_host=True)
        identity = ledger.reserve(10)
        ledger.update(identity, state='spawn_pending')
        e.pilot.atomic(RUN/'configuration.json', configuration)
        e.pilot.atomic(e.PROGRESS, {**current, 'current_identity':identity,
                                   'guard_session':configuration['guard_session'],
                                   'in_progress':'operator_reinitialization',
                                   'fresh_reset_transactions':True})
        e.log({'event':'operator_reinitialization_started','sample':10,'old_identity':previous,
               'new_identity':identity,'recovery_count':4,'guard_session':configuration['guard_session']})
        e.restart_recovery.HERE = RUN
        e.restart_recovery.restore_and_return(identity,watch,samples[9])
        e.restart_recovery.preflight(identity,samples[9],allow_cancel_check=True)
        ledger.update(identity,state='active',unresolved_spawn=False)
        e.pilot.atomic(e.PROGRESS,{**e.state(),'in_progress':None,'stopped':None})
        e.log({'event':'operator_reinitialization_verified','sample':10,'identity':identity,'recovery_count':4})
    finally:
        watch.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('initialize','run','trial'))
    parser.add_argument('number', type=int, nargs='?')
    parser.add_argument('--diagnosis', type=Path)
    args = parser.parse_args()
    RUN.mkdir(parents=True, exist_ok=True)
    e.os.environ.update(e.OPTIONS)
    e.os.environ['SORTING_FRESH_RESET_TRANSPORT'] = '1'
    e.pilot.log = e.log
    samples = e.sequence()
    if args.action == 'trial':
        w.require(args.number is not None and 10 <= args.number <= 20, 'Only samples 10–20 are authorized')
        e.trial(args.number, samples)
        return
    with (RUN/'supervisor.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.action == 'initialize':
            w.require(args.diagnosis is not None, 'The accepted plan-only diagnostic is required')
            initialize(samples, args.diagnosis)
            return
        while e.state()['next_trial'] <= 20:
            current = e.state()
            w.require(not current['stopped'] and not current['in_progress'], 'Continuation is held')
            w.require(current['automatic_recoveries'] >= 4, 'Recovery count was lost')
            subprocess.run([sys.executable, '-u', __file__, 'trial', str(current['next_trial'])], check=True)


if __name__ == '__main__':
    main()
