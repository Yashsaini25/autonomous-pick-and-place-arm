"""Passively sample the Gazebo server's scheduling across observed feedback gaps."""

import argparse
import json
from pathlib import Path
import time


def sample(pid, output, seconds):
    proc = Path(f'/proc/{pid}')
    group = Path('/sys/fs/cgroup')/(proc/'cgroup').read_text().strip().split(':',2)[2].lstrip('/')
    ancestors = [p for p in (group,*group.parents) if p.is_relative_to('/sys/fs/cgroup')]
    limits = {str(p):(p/'cpu.max').read_text().strip() for p in ancestors if (p/'cpu.max').exists()}
    with output.open('x') as stream:
        stream.write(json.dumps(dict(cpu_limits=limits))+'\n')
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
                next_host=now+.5
            stream.write(json.dumps(row,separators=(',',':'))+'\n')
            time.sleep(.008)


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('manifest',type=Path)
    cli.add_argument('output',type=Path)
    cli.add_argument('--seconds',type=int,default=90)
    args = cli.parse_args()
    if not 1<=args.seconds<=180:
        cli.error('--seconds must be between 1 and 180')
    server = next(int(pid) for name,pid,_ in
                  (line.split() for line in args.manifest.read_text().splitlines())
                  if name=='gazebo-server')
    sample(server,args.output,args.seconds)
