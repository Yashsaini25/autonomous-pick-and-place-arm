"""Verify only the Fast DDS settings on the managed launcher and its participants."""

import argparse
import json
import os
from pathlib import Path

KEYS = ('RMW_IMPLEMENTATION', 'FASTDDS_BUILTIN_TRANSPORTS',
        'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')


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


def read_proc(pid):
    values = {}
    for entry in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0'):
        key, _, value = entry.partition(b'=')
        name = os.fsdecode(key)
        if name in KEYS:
            values[name] = os.fsdecode(value)
    return values


def descendants(roots):
    children = {}
    for path in Path('/proc').iterdir():
        if not path.name.isdecimal():
            continue
        try:
            _, parent, *_ = (path/'stat').read_text().rsplit(')', 1)[1].split()
        except FileNotFoundError:
            continue
        children.setdefault(int(parent), []).append(int(path.name))
    todo = list(roots.items())
    while todo:
        pid, label = todo.pop()
        yield pid, label
        todo.extend((child,f'{label}/child') for child in children.get(pid, ()))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('case',choices=('default-dds','udpv4'))
    cli.add_argument('output',type=Path)
    cli.add_argument('pids',type=int,nargs='*')
    cli.add_argument('--manifest',type=Path)
    args = cli.parse_args()
    participants = {'launcher': os.environ}
    if args.pids:
        native, production = args.pids
        participants['native_receiver'] = read_proc(native)
        participants['production_receiver'] = read_proc(production)
    if args.manifest is not None:
        roots = {int(pid): name for name,pid,_ in
                 map(str.split,args.manifest.read_text().splitlines())}
        for pid, name in descendants(roots):
            try:
                participants[f'{name}[{pid}]'] = read_proc(pid)
            except FileNotFoundError:
                if pid in roots:
                    raise
    expected = verify(args.case,participants)
    with args.output.open('x') as stream:
        json.dump(dict(case=args.case,expected=expected,
                       environments={name:configuration(env) for name,env in participants.items()}),
                  stream,indent=2)
        stream.write('\n')


if __name__ == '__main__':
    main()
