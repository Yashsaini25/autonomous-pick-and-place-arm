"""Compare matched default and pinned stationary Update captures."""

import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.with_name(name)) for name in (
    '2026-12-08_workstation_pre_create',
    '2026-12-08_workstation_initial_arm_three_color',
    '2026-12-07_workstation_update_profile',
)]
from align import scheduler_window
from audit import analyze
from summarize import read_spans


def metrics(run):
    result = analyze(run)
    times = result['timeline_ns']
    with (run/'phases.waits.txt').open() as trace:
        packets = read_spans(trace)
    with (run/'scheduler.jsonl').open() as trace:
        scheduler = [row for line in trace if 'schedstat' in (row := json.loads(line))]
    for row in scheduler:
        row['monotonic_ns'] = round(row['wall_s']*1e9)
    bounds = {'staging': ('staging_start', 'preflight_start'),
              'preflight': ('preflight_start', 'planning_start'),
              'planning': ('planning_start', 'planning_end')}
    output = {}
    for phase, (first,last) in bounds.items():
        a,b = times[first],times[last]
        window = scheduler_window(scheduler,a,b)
        data = window['counter_delta_inside']
        if data is not None:
            interval_ms = (data['last_sample_ns']-data['first_sample_ns'])/1e6
            data['runnable_wait_per_second_ms'] = data['runnable_wait_ms']*1000/interval_ms
        callbacks = [dict(cb, iteration=iteration, packet=packet['kind'])
                     for iteration,packet in packets.items() for cb in packet['callbacks']
                     if cb['name'].endswith('::Physics') and a <= cb['end_ns'] < b]
        stream = result['phase_summaries'][phase]['native/arm']['dds_source_gap']
        output[phase] = dict(runnable_and_cpu=data, scheduler_samples=len(window['samples']),
            largest_sample_interval_ms=window['max_overlapping_sample_interval_ms'],
            states=window['states'], wait_channels=window['wait_channels'],
            recorded_physics_callbacks=len(callbacks),
            longest_physics_callback=max(callbacks,key=lambda c:c['wall_ms'],default=None),
            most_cpu_physics_callback=max(callbacks,key=lambda c:c['thread_cpu_ms'],default=None),
            arm_publication_gaps=stream)
    return output


def compare(default, pinned):
    paths = {'default': default, 'pinned': pinned}
    configs = {}
    for mode, path in paths.items():
        if (path/'experiment-exit.txt').read_text().strip() != '0':
            raise ValueError(f'The {mode} workload did not complete successfully')
        before = json.loads((path/'affinity-before-staging.json').read_text())
        after = json.loads((path/'affinity-after-workload.json').read_text())
        config = before['config']
        workload = json.loads((path/'staging-affinity.json').read_text())
        if after['config'] != config or workload['effective_cpus'] != config['workload']:
            raise ValueError(f'The {mode} affinity evidence differs from the planned mask')
        configs[mode] = config
    if (configs['default']['simulation_cpu'] is not None
            or configs['pinned']['simulation_cpu'] is None
            or configs['default']['allowed'] != configs['pinned']['allowed']):
        raise ValueError('Expected matched default and single-vCPU pinned captures')
    for file in ('initial-scene-layout.json','library-checksums.txt','update-build-checksums.txt'):
        if (default/file).read_bytes() != (pinned/file).read_bytes():
            raise ValueError(f'The captures disagree on {file}')
    return dict(affinity=configs, metrics={mode:metrics(path) for mode,path in paths.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('default',type=Path)
    parser.add_argument('pinned',type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.default,args.pinned),indent=2))
