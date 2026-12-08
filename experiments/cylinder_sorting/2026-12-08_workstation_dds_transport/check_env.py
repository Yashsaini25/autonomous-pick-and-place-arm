"""Verify Fast DDS settings and process identities for a stationary capture."""

import argparse
import json
import os
from pathlib import Path
import re

KEYS = ('RMW_IMPLEMENTATION', 'FASTDDS_BUILTIN_TRANSPORTS',
        'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')
RECEIVERS = ('native_receiver', 'production_receiver')
LONG_RUNNING = ('robot-description', 'gazebo-server', 'moveit', 'actuator-watchdog')
CONTROLLERS = {'joint_state_broadcaster', 'arm_controller', 'gripper_controller'}
ACTIVE_MESSAGE = 'All three controllers are active.'


def configuration(environment):
    return {key: environment.get(key) for key in KEYS}


def verify(case, participants):
    expected = {'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4' if case == 'udpv4' else None,
                'FASTRTPS_DEFAULT_PROFILES_FILE': None,
                'FASTDDS_DEFAULT_PROFILES_FILE': None}
    for participant, env in participants.items():
        if configuration(env) != expected:
            raise RuntimeError(f'Unexpected Fast DDS environment for {participant}: {configuration(env)}')
    return expected


def manifest(path):
    rows = [line.split() for line in path.read_text().splitlines()]
    identities = {name: (int(pid), int(tick)) for name, pid, tick in rows}
    if len(identities) != len(rows) or len({pid for pid, _ in identities.values()}) != len(rows):
        raise RuntimeError('Invalid managed process registry: duplicate process name or PID')
    return identities


def process_stat(pid):
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(') ', 1)[1].split()
    return fields[0], int(fields[1]), int(fields[19])


def read_proc(pid):
    values = {}
    for entry in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0'):
        key, _, value = entry.partition(b'=')
        name = os.fsdecode(key)
        if name in KEYS:
            values[name] = os.fsdecode(value)
    return configuration(values)


def live_process(name, pid, expected_tick=None):
    try:
        state, _, tick = process_stat(pid)
        if expected_tick is not None and tick != expected_tick:
            raise RuntimeError(f'{name} PID {pid} was reused')
        if state in ('Z', 'X'):
            raise RuntimeError(f'{name} PID {pid} is no longer live')
        env = read_proc(pid)
        state, _, current_tick = process_stat(pid)
    except FileNotFoundError as exc:
        raise RuntimeError(f'{name} PID {pid} is missing') from exc
    if current_tick != tick or state in ('Z', 'X'):
        raise RuntimeError(f'{name} PID {pid} changed during the environment check')
    return dict(pid=pid, start_tick=tick, environment=env)


def descendants(roots):
    children = {}
    for path in Path('/proc').iterdir():
        if not path.name.isdecimal():
            continue
        pid = int(path.name)
        try:
            state, parent, tick = process_stat(pid)
        except FileNotFoundError:
            continue
        if state not in ('Z', 'X'):
            children.setdefault(parent, []).append((pid, tick))
    todo = [(pid, name) for name, (pid, _) in roots.items()]
    while todo:
        parent, label = todo.pop()
        for child, tick in children.get(parent, ()):
            name = f'{label}/child'
            yield name, child, tick
            todo.append((child, name))


def verify_spawners(log):
    activated = re.findall(r'^\[spawner-(\d+)\].*Configured and activated (\w+)\s*$', log, re.M)
    finished = re.findall(r'^\[INFO\] \[spawner-(\d+)\]: process has finished cleanly \[pid (\d+)\]\s*$', log, re.M)
    if (len(activated) != len(CONTROLLERS) or {name for _, name in activated} != CONTROLLERS
            or len(finished) != len(CONTROLLERS)
            or {index for index, _ in finished} != {index for index, _ in activated}
            or len({index for index, _ in finished}) != len(CONTROLLERS)
            or len({pid for _, pid in finished}) != len(CONTROLLERS)
            or re.search(r'^\[ERROR\] \[spawner-', log, re.M)):
        raise RuntimeError('Missing clean activation and exit evidence for the three controller spawners')
    names = dict(activated)
    return {names[index]: int(pid) for index, pid in finished}


def verify_robot_stack(case, identity, captured, exit_status, log, controller_probe):
    pid, tick = identity
    if captured['case'] != case or (captured['pid'], captured['start_tick']) != identity:
        raise RuntimeError('Robot-stack DDS snapshot does not match the registered process identity')
    verify(case, {'robot-stack': captured['environment']})
    try:
        _, _, current_tick = process_stat(pid)
    except FileNotFoundError:
        pass
    else:
        if current_tick != tick:
            raise RuntimeError(f'robot-stack PID {pid} was reused')
        raise RuntimeError(f'robot-stack PID {pid} has not exited')
    if exit_status.strip() != '0':
        raise RuntimeError('Robot-stack launcher did not exit cleanly')
    spawners = verify_spawners(log)
    if ACTIVE_MESSAGE not in controller_probe.splitlines():
        raise RuntimeError('Current active-controller probe did not pass')
    return dict(captured, status='exited_cleanly', spawners=spawners, controllers_active=True)


def live_roots(registry):
    required = {*LONG_RUNNING, 'robot-stack'}
    if missing := required - registry.keys():
        raise RuntimeError(f'Missing managed processes: {", ".join(sorted(missing))}')
    return {name: identity for name, identity in registry.items() if name != 'robot-stack'}


def write_json(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, indent=2)
        stream.write('\n')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('case', choices=('default-dds', 'udpv4'))
    cli.add_argument('output', type=Path)
    cli.add_argument('pids', type=int, nargs='*')
    cli.add_argument('--manifest', type=Path)
    cli.add_argument('--capture-robot-stack', action='store_true')
    cli.add_argument('--startup-receivers', type=Path)
    cli.add_argument('--robot-stack-log', type=Path)
    args = cli.parse_args()
    case, output = args.case, args.output
    if args.capture_robot_stack:
        if args.manifest is None or args.pids or args.startup_receivers or args.robot_stack_log:
            cli.error('Recording the one-shot launcher requires only its managed registry')
        captured = live_process('robot-stack', *manifest(args.manifest)['robot-stack'])
        verify(case, {'robot-stack': captured['environment']})
        write_json(output, dict(captured, case=case))
        return

    participants = {'launcher': os.environ}
    identities = {}
    before = json.loads(args.startup_receivers.read_text()) if args.startup_receivers else None
    if args.manifest and (len(args.pids) != len(RECEIVERS) or not before or not args.robot_stack_log):
        cli.error('The pre-staging audit requires both receivers, their startup snapshot, and the spawner log')
    if before and before['case'] != case:
        raise RuntimeError('Receiver startup snapshot has a different DDS case')
    if args.pids:
        for name, pid in zip(RECEIVERS, args.pids, strict=True):
            start_tick = None
            if before:
                previous = before['identities'][name]
                if previous['pid'] != pid:
                    raise RuntimeError(f'{name} PID changed after launch')
                start_tick = previous['start_tick']
            identities[name] = live_process(name, pid, start_tick)
    robot_stack = None
    if args.manifest:
        registry = manifest(args.manifest)
        roots = live_roots(registry)
        for name, (pid, tick) in roots.items():
            identities[f'{name}[{pid}]'] = live_process(name, pid, tick)
        for name, pid, tick in descendants(roots):
            try:
                identities[f'{name}[{pid}]'] = live_process(name, pid, tick)
            except RuntimeError as exc:
                if not isinstance(exc.__cause__, FileNotFoundError):
                    raise
        folder = output.parent
        robot_stack = verify_robot_stack(
            case, registry['robot-stack'],
            json.loads((folder / 'dds-robot-stack-live.json').read_text()),
            (folder / 'dds-robot-stack-exit.txt').read_text(),
            args.robot_stack_log.read_text(),
            (folder / 'dds-controllers-before-staging.log').read_text())
    participants.update((name, row['environment']) for name, row in identities.items())
    if robot_stack:
        participants['robot-stack'] = robot_stack['environment']
    expected = verify(case, participants)
    write_json(output, dict(case=case, expected=expected, identities=identities, robot_stack=robot_stack,
                            environments={name: configuration(env) for name, env in participants.items()}))


if __name__ == '__main__':
    main()
