"""Apply the validated stopped-host restart recovery to a pending next spawn."""
import subprocess

import evaluate as e

w = e.w


def main():
    e.os.environ.update(e.OPTIONS)
    e.pilot.log = e.log
    samples = e.sequence()
    current = e.state()
    number = current['next_trial']
    ledger = e.pilot.IdentityLedger(e.LEDGER)
    w.require(2 <= number <= len(samples) and not current['in_progress']
              and current['automatic_recoveries'] < e.MAX_RECOVERIES
              and current['stopped'].startswith('Spawn or MoveIt add was unconfirmed'),
              'The saved failure does not admit this restart recovery')
    w.require(not (e.RUN / f'result_{number:02}.json').exists(),
              'The pending trial already has a terminal result')
    previous = e.read_result(number-1)
    w.require(previous['outcome'] == 'ABORTED', 'Expected preserved aborted outcome')
    pending, = [identity for identity, item in ledger._load()['instances'].items()
                if item.get('sample') == number and item.get('unresolved_spawn')
                and item['state'] == 'active']
    watch = e.pilot.MemoryWatch(e.RUN / f'restart_{number:02}.memory.jsonl',
                                 lambda: 'reconciling pending scene transaction', rss_ceiling_mib=512)
    watch.start()
    try:
        e.init_ros()
        node = w.PlanNode()
        monitor = None
        try:
            guard = e.verify_runtime(node)
            w.require(guard.path.name == current.get('guard_session', previous['guard_session']),
                      'Unexpected old runtime session')
            monitor = e.pilot.FeedbackMonitor(lambda _: None, lambda: 'restart boundary',
                                               e.RUN / f'restart_{number:02}.feedback.jsonl')
            backend = e.pilot.Backend(node, e.pilot.GazeboNode(), fresh_readback=True)
            e.pilot.preflight(node, backend, monitor, pending, allow_cancel_check=True)
            e.pilot.verify_spec(backend, e.pilot.mk_spec(samples[number-1], pending))
            old = guard.path.name
            prior = (guard.path / 'prior-stopped-guards.txt').read_text().splitlines()
            manifest = e.ROOT / 'logs' / 'sim-processes' / f'{old}.tsv'
            old_pids = [int(line.split('\t')[1]) for line in manifest.read_text().splitlines()]
            guard.check()
            watch.check()
        finally:
            if monitor is not None:
                monitor.close()
            node.destroy_node()
            w.rclpy.shutdown()
        current.update(in_progress='restart_recovery', automatic_recoveries=current['automatic_recoveries']+1)
        e.pilot.atomic(e.PROGRESS, current)
        e.log({'event':'recovery_reserved', 'next_trial':number, 'count':current['automatic_recoveries'],
               'old_identity':pending, 'old_session':old})
        subprocess.run([str(e.ROOT / 'scripts/stop_sim.sh')], check=True)
        w.require(all(e.restart_recovery.process_gone(pid) for pid in old_pids),
                  'A prior service host still exists after shutdown')
        for name in ('gz-sim-main','move_group'):
            w.require(subprocess.run(['pgrep','-x',name],stdout=subprocess.DEVNULL).returncode == 1,
                      f'An old {name} service still exists')
        ledger.update(pending, state='retired', unresolved_spawn=False)
        e.log({'event':'old_service_hosts_terminated', 'old_session':old, 'retired':pending})
        command = [str(e.ROOT / 'scripts/start_sim.sh'), '--no-scene', '--robot-model', 'realistic',
                   '--actuator-profile', 'provisional', '--controller-profile', 'gain-0.2',
                   '--performance-profile', 'velocity-1']
        for session in [*prior, old]:
            command.extend(('--prior-stopped-guard', session))
        subprocess.run(command, check=True)
        watch.check()
        identity = ledger.reserve(number)
        ledger.update(identity, state='spawn_pending')
        evidence = e.RUN / f'recovery_{number:02}'
        evidence.mkdir()
        e.restart_recovery.HERE = evidence
        e.restart_recovery.restore_and_return(identity, watch, samples[number-1])
        ledger.update(identity, state='active', unresolved_spawn=False)
        e.restart_recovery.preflight(identity, samples[number-1], allow_cancel_check=True)
        e.init_ros()
        node = w.PlanNode()
        try:
            new = e.verify_runtime(node).path.name
        finally:
            node.destroy_node()
            w.rclpy.shutdown()
        e.log({'event':'recovery_complete', 'next_trial':number, 'new_id':identity,
               'new_session':new, 'fresh_reset_transactions':True})
        current.update(stopped=None, in_progress=None, current_identity=identity,
                       guard_session=new, fresh_reset_transactions=True)
        e.pilot.atomic(e.PROGRESS, current)
    finally:
        watch.close()


if __name__ == '__main__':
    main()
