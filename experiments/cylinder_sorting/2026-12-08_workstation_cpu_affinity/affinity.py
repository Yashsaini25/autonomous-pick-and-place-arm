"""Apply and verify the stationary comparison's per-thread CPU affinity."""

import argparse
import json
import os
from pathlib import Path
import re
import sys


def allowed():
    return sorted(os.sched_getaffinity(0))


def write(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, indent=2, sort_keys=True)
        stream.write('\n')


def plan(case, output):
    cpus = allowed()
    cpu = None
    if case != 'default':
        match = re.fullmatch('pin:([0-9]+)', case)
        if match is None or int(match[1]) not in cpus or len(cpus) < 2:
            raise ValueError(f'Choose a pinned CPU from the effective set {cpus}, with another CPU available')
        cpu = int(match[1])
    config = dict(case=case, allowed=cpus, simulation_cpu=cpu,
                  workload=[v for v in cpus if v != cpu])
    write(output, config)
    print(f"Affinity {case}: simulation {[cpu] if cpu is not None else cpus}, "
          f"Gazebo workers {cpus}, MoveIt and staging {config['workload']}.")


def session_ids(manifest):
    entries = {}
    for name, pid, tick in map(str.split, manifest.read_text().splitlines()):
        if name not in ('gazebo-server', 'moveit'):
            continue
        pid = int(pid)
        path = Path(f'/proc/{pid}')
        fields = (path/'stat').read_text().rsplit(')', 1)[1].split()
        if path.stat().st_uid != os.getuid() or fields[19] != tick or os.getpgid(pid) != pid:
            raise RuntimeError(f'Managed identity changed for {name}')
        entries[name] = pid
    return entries['gazebo-server'], entries['moveit']


def moveit_masks(leader):
    masks = {}
    groups = set()
    children = {}
    for proc in Path('/proc').iterdir():
        if not proc.name.isdecimal():
            continue
        pid = int(proc.name)
        try:
            _, parent, group, *_ = (proc/'stat').read_text().rsplit(')', 1)[1].split()
            children.setdefault(int(parent), []).append(pid)
            if int(group) == leader:
                groups.add(pid)
        except FileNotFoundError:
            continue
    pending = list(groups | {leader})
    seen = set()
    while pending:
        pid = pending.pop()
        if pid in seen:
            continue
        seen.add(pid)
        pending.extend(children.get(pid, ()))
        proc = Path(f'/proc/{pid}')
        try:
            if proc.stat().st_uid != os.getuid():
                raise RuntimeError(f'Unexpected owner in the managed MoveIt tree: {pid}')
            for task in (proc/'task').iterdir():
                tid = int(task.name)
                try:
                    masks[tid] = sorted(os.sched_getaffinity(tid))
                except ProcessLookupError:
                    continue
        except (FileNotFoundError, ProcessLookupError):
            continue
    if leader not in masks:
        raise RuntimeError('The managed MoveIt process group is unavailable')
    return masks


def server_masks(server):
    masks = {}
    for task in Path(f'/proc/{server}/task').iterdir():
        tid = int(task.name)
        try:
            masks[tid] = sorted(os.sched_getaffinity(tid))
        except ProcessLookupError:
            continue
    return masks


def configure(config, manifest, coverage, output, *, verify_only=False):
    if allowed() != config['allowed']:
        raise RuntimeError('The effective guest CPU set changed since the affinity plan was written')
    server, moveit = session_ids(manifest)
    if coverage == Path('-'):
        if config['case'] != 'default':
            raise RuntimeError('Passive affinity verification only supports the default CPU masks')
    else:
        record = coverage.read_text()
        fields = record.split()
        if fields[4] == 'postupdate_coverage' and config['case'] == 'default':
            # PostUpdate coverage is emitted only by the server main barrier hook.
            sys.path.insert(0, str(Path(__file__).resolve().parent.with_name('2026-12-06_workstation_memory_5gb')))
            from analyze_workers import report
            if report(record)['pid'] != server:
                raise RuntimeError('PostUpdate coverage does not identify the managed server')
        elif fields[4] != 'update_coverage' or int(fields[1]) != server or int(fields[6]) != server:
            raise RuntimeError('Update coverage does not identify the managed main simulation thread')
    before = dict(gazebo=server_masks(server), moveit=moveit_masks(moveit))
    cpu = config['simulation_cpu']
    if cpu is not None and not verify_only:
        if before['gazebo'].get(server) != config['allowed']:
            raise RuntimeError('The simulator already has a different CPU mask')
        for tid in before['moveit']:
            try:
                os.sched_setaffinity(tid, config['workload'])
            except ProcessLookupError:
                continue
        os.sched_setaffinity(server, [cpu])
    after = dict(gazebo=server_masks(server), moveit=moveit_masks(moveit))
    if after['gazebo'].get(server) != ([cpu] if cpu is not None else config['allowed']):
        raise RuntimeError('The verified Gazebo simulation thread has the wrong effective affinity')
    workers = {tid: mask for tid, mask in after['gazebo'].items() if tid != server}
    if not workers or any(mask != config['allowed'] for mask in workers.values()):
        raise RuntimeError('A Gazebo non-main thread cannot use the full allowed CPU set')
    if any(mask != config['workload'] for mask in after['moveit'].values()):
        raise RuntimeError('A managed MoveIt thread has the wrong effective CPU mask')
    write(output, dict(config=config, simulation_tid=server, moveit_group=moveit, before=before, after=after))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest='command', required=True)
    preview = commands.add_parser('plan')
    preview.add_argument('case')
    preview.add_argument('output', type=Path)
    setup = commands.add_parser('configure')
    for name in ('plan', 'manifest', 'coverage', 'output'):
        setup.add_argument(name, type=Path)
    setup.add_argument('--verify-only', action='store_true')
    workload = commands.add_parser('run')
    workload.add_argument('plan', type=Path)
    workload.add_argument('output', type=Path)
    workload.add_argument('argv', nargs=argparse.REMAINDER)
    args = cli.parse_args()
    if args.command == 'plan':
        plan(args.case, args.output)
        return
    config = json.loads(args.plan.read_text())
    if args.command == 'configure':
        configure(config, args.manifest, args.coverage, args.output, verify_only=args.verify_only)
        return
    if allowed() != config['allowed']:
        raise RuntimeError('The staging process inherited an unexpected CPU mask')
    if config['simulation_cpu'] is not None:
        os.sched_setaffinity(0, config['workload'])
    if allowed() != config['workload']:
        raise RuntimeError('The staging process has the wrong effective CPU mask')
    write(args.output, dict(pid=os.getpid(), effective_cpus=allowed()))
    argv = args.argv[1:] if args.argv[:1] == ['--'] else args.argv
    if not argv:
        cli.error('The staging command is required')
    os.execvp(argv[0], argv)


if __name__ == '__main__':
    main()
