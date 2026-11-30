"""Run a command while logging VM available memory every 30 seconds."""

import argparse
import datetime
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def available_kib():
    return next(int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()
                if line.startswith('MemAvailable:'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command and args.command[0] == '--' else args.command
    if not command:
        parser.error('supply a command after --')

    with args.log.open('x', buffering=1) as log:
        log.write('timestamp_local,available_mib,total_mib\n')
        child = subprocess.Popen(command)
        next_sample = time.monotonic()
        try:
            while child.poll() is None:
                now = time.monotonic()
                if now >= next_sample:
                    values = {line.split()[0].rstrip(':'): int(line.split()[1])
                              for line in Path('/proc/meminfo').read_text().splitlines()
                              if line.startswith(('MemAvailable:', 'MemTotal:'))}
                    available = values['MemAvailable']
                    log.write(f"{datetime.datetime.now().astimezone().isoformat()},"
                              f"{available/1024:.1f},{values['MemTotal']/1024:.1f}\n")
                    if available < 1024*1024:
                        log.write('STOP: available memory fell below 1 GiB\n')
                        child.send_signal(signal.SIGINT)
                        return 125
                    next_sample = now + 30.
                time.sleep(min(.5, max(.05, next_sample-time.monotonic())))
            return child.returncode
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=10.)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


if __name__ == '__main__':
    sys.exit(main())
