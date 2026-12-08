import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import check_env


class EnvironmentAuditTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.output = self.root / 'dds-managed-before-staging.json'
        self.registry = {name: (pid, pid * 2) for pid, name in enumerate(
            (*check_env.LONG_RUNNING, 'robot-stack'), start=10)}
        self.env = check_env.verify('udpv4', {})
        self.stats = {pid: ('S', 1, tick) for name, (pid, tick) in self.registry.items()
                      if name != 'robot-stack'}
        self.stats.update({20: ('S', 1, 40), 21: ('S', 1, 42)})
        manifest = self.root / 'manifest.tsv'
        manifest.write_text(''.join(f'{name}\t{pid}\t{tick}\n'
                                    for name, (pid, tick) in self.registry.items()))
        receiver_snapshot = self.root / 'dds-receivers-before-launch.json'
        self.save(receiver_snapshot, dict(case='udpv4', identities={
            name: dict(pid=pid, start_tick=pid * 2)
            for name, pid in zip(check_env.RECEIVERS, (20, 21), strict=True)
        }))
        self.pid, self.tick = self.registry['robot-stack']
        self.save(self.root / 'dds-robot-stack-live.json',
                  dict(case='udpv4', pid=self.pid, start_tick=self.tick, environment=self.env))
        (self.root / 'dds-robot-stack-exit.txt').write_text('0\n')
        (self.root / 'dds-controllers-before-staging.log').write_text(check_env.ACTIVE_MESSAGE + '\n')
        self.stack_log = self.root / 'robot-stack.log'
        self.stack_log.write_text(''.join(
            f'[spawner-{n}] [INFO] [12345.1] [spawner_{name}]: Configured and activated {name}\n'
            f'[INFO] [spawner-{n}]: process has finished cleanly [pid {200+n}]\n'
            for n, name in enumerate(sorted(check_env.CONTROLLERS), start=1)))
        self.args = ['check_env', 'udpv4', str(self.output), '20', '21', '--manifest', str(manifest),
                     '--startup-receivers', str(receiver_snapshot), '--robot-stack-log', str(self.stack_log)]

    @staticmethod
    def save(path, data):
        path.write_text(json.dumps(data))

    def stat(self, pid):
        if pid not in self.stats:
            raise FileNotFoundError(pid)
        return self.stats[pid]

    def run_audit(self):
        with (patch.object(sys, 'argv', self.args),
              patch.dict(check_env.os.environ, {k: v for k, v in self.env.items() if v}, clear=True),
              patch.object(check_env, 'process_stat', side_effect=self.stat),
              patch.object(check_env, 'read_proc', return_value=self.env),
              patch.object(check_env, 'descendants', return_value=())):
            check_env.main()

    def test_expected_clean_exit(self):
        self.run_audit()
        data = json.loads(self.output.read_text())
        self.assertEqual(data['robot_stack']['status'], 'exited_cleanly')
        self.assertEqual(data['robot_stack']['start_tick'], self.tick)
        self.assertEqual(set(data['robot_stack']['spawners']), check_env.CONTROLLERS)
        self.assertEqual(data['identities']['native_receiver']['start_tick'], 40)
        self.assertEqual(data['environments']['robot-stack'], self.env)

    def test_missing_long_running_process_fails(self):
        pid, _ = self.registry['gazebo-server']
        del self.stats[pid]
        with self.assertRaisesRegex(RuntimeError, 'gazebo-server PID .* is missing'):
            self.run_audit()
        self.assertFalse(self.output.exists())

    def test_reused_robot_stack_pid_fails(self):
        self.stats[self.pid] = ('S', 1, self.tick + 1)
        with self.assertRaisesRegex(RuntimeError, 'robot-stack PID .* was reused'):
            self.run_audit()
        self.assertFalse(self.output.exists())

    def test_wrong_historical_robot_stack_identity_fails(self):
        captured = self.root / 'dds-robot-stack-live.json'
        record = json.loads(captured.read_text())
        record['start_tick'] += 1
        self.save(captured, record)
        with self.assertRaisesRegex(RuntimeError, 'does not match the registered process identity'):
            self.run_audit()

    def test_capture_requires_live_robot_stack(self):
        manifest = self.root / 'manifest.tsv'
        self.args = ['check_env', 'udpv4', str(self.output),
                     '--manifest', str(manifest), '--capture-robot-stack']
        with self.assertRaisesRegex(RuntimeError, 'robot-stack PID .* is missing'):
            self.run_audit()
        self.stats[self.pid] = ('S', 1, self.tick)
        self.run_audit()
        self.assertEqual(json.loads(self.output.read_text()),
                         dict(pid=self.pid, start_tick=self.tick, case='udpv4', environment=self.env))

    def test_reused_receiver_pid_fails(self):
        self.stats[20] = ('S', 1, 144)
        with self.assertRaisesRegex(RuntimeError, 'native_receiver PID 20 was reused'):
            self.run_audit()

    def test_reused_long_running_pid_fails(self):
        pid, tick = self.registry['gazebo-server']
        self.stats[pid] = ('S', 1, tick + 1)
        with self.assertRaisesRegex(RuntimeError, 'gazebo-server PID .* was reused'):
            self.run_audit()

    def test_missing_spawner_exit_fails(self):
        self.stack_log.write_text(self.stack_log.read_text().replace('finished cleanly', 'died'))
        with self.assertRaisesRegex(RuntimeError, 'Missing clean activation and exit evidence'):
            self.run_audit()

    def test_inactive_controller_fails(self):
        (self.root / 'dds-controllers-before-staging.log').write_text('arm_controller=inactive\n')
        with self.assertRaisesRegex(RuntimeError, 'active-controller probe did not pass'):
            self.run_audit()
