"""Passively sample the Gazebo server's scheduling across observed feedback gaps."""

import argparse
import json
import os
from pathlib import Path
import time


def process_resources(pid):
    paths = [Path(f'/proc/{pid}')]
    entries = {}
    while paths:
        proc = paths.pop()
        try:
            fields = (proc/'stat').read_text().rsplit(')',1)[1].split()
            status = (proc/'status').read_text().splitlines()
            children = (proc/'task'/proc.name/'children').read_text().split()
        except FileNotFoundError:
            continue
        paths.extend(Path('/proc')/child for child in children)
        selected = {item.split(':')[0]:int(item.split()[1]) for item in status
                    if item.startswith(('VmRSS:','VmSwap:','VmHWM:','voluntary_ctxt_switches:',
                                        'nonvoluntary_ctxt_switches:'))}
        selected.update(cpu_ticks=int(fields[11])+int(fields[12]),major_faults=int(fields[9]))
        entries[proc.name] = selected
    return entries


def thread_resources(proc):
    entries = {}
    for task in (proc/'task').iterdir():
        try:
            sched = tuple(map(int,(task/'schedstat').read_text().split()))
            name = (task/'comm').read_text().strip()
            status = (task/'status').read_text().splitlines()
        except FileNotFoundError:
            continue
        switches = [int(line.split()[1]) for line in status
                    if line.startswith(('voluntary_ctxt_switches:','nonvoluntary_ctxt_switches:'))]
        entries[task.name] = dict(name=name,schedstat=sched,switches=switches)
    return entries


def sample(pid, output, seconds, pids=None):
    proc = Path(f'/proc/{pid}')
    group = Path('/sys/fs/cgroup')/(proc/'cgroup').read_text().strip().split(':',2)[2].lstrip('/')
    ancestors = [p for p in (group,*group.parents) if p.is_relative_to('/sys/fs/cgroup')]
    limits = {str(p):(p/'cpu.max').read_text().strip() for p in ancestors if (p/'cpu.max').exists()}
    with output.open('x', buffering=1) as stream:
        stream.write(json.dumps(dict(cpu_limits=limits,ticks_per_second=os.sysconf('SC_CLK_TCK')))+'\n')
        start = next_host = time.monotonic()
        while time.monotonic()-start<seconds:
            try:
                fields = (proc/'stat').read_text().rsplit(')',1)[1].split()
                sched = tuple(map(int,(proc/'schedstat').read_text().split()))
                wait_channel = (proc/'wchan').read_text().strip()
            except FileNotFoundError:
                break
            now = time.monotonic()
            row = dict(wall_s=now,state=fields[0],cpu=int(fields[36]),
                       schedstat=sched,wait_channel=wait_channel)
            if now>=next_host:
                row.update(host_cpu=Path('/proc/stat').read_text().splitlines()[0],
                           cpu_pressure=Path('/proc/pressure/cpu').read_text().splitlines(),
                           throttling={str(p):[line for line in (p/'cpu.stat').read_text().splitlines()
                                               if line.startswith(('nr_periods','nr_throttled','throttled_usec'))]
                                       for p in ancestors if (p/'cpu.stat').exists()})
                if pids is not None:
                    row.update(processes={name:process_resources(parent) for name,parent in pids.items()},
                               server_threads=thread_resources(proc),
                               memory_pressure=Path('/proc/pressure/memory').read_text().splitlines(),
                               memory={line.split(':')[0]:int(line.split()[1])
                                       for line in Path('/proc/meminfo').read_text().splitlines()
                                       if line.startswith(('MemAvailable:','SwapFree:','SwapTotal:'))},
                               vmstat={name:int(value) for name,value in
                                       (line.split() for line in Path('/proc/vmstat').read_text().splitlines())
                                       if name in ('pswpin','pswpout','pgmajfault')})
                next_host=now+.5
            stream.write(json.dumps(row,separators=(',',':'))+'\n')
            time.sleep(.008)


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('manifest',type=Path)
    cli.add_argument('output',type=Path)
    cli.add_argument('--seconds',type=int,default=90)
    cli.add_argument('--resources',action='store_true',help='Sample process and server-thread counters')
    args = cli.parse_args()
    if not 1<=args.seconds<=420:
        cli.error('--seconds must be between 1 and 420')
    pids = {name:int(pid) for name,pid,_ in
            (line.split() for line in args.manifest.read_text().splitlines())}
    sample(pids['gazebo-server'],args.output,args.seconds,pids if args.resources else None)
