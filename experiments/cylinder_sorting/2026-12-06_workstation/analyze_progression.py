"""Attribute raw Gazebo update gaps to their measured phase intervals."""

import argparse
from bisect import bisect_left, bisect_right
import json
from pathlib import Path

from analyze_state_sources import percentiles, summarize_ros
from capture_progression import PACKET_SIZE, RECEIPT, STEP


def samples(stream):
    size = RECEIPT.size+PACKET_SIZE
    while packet:=stream.read(size):
        if len(packet)!=size:
            raise ValueError('Phase timing file ends in a partial batch')
        received, = RECEIPT.unpack_from(packet)
        rows = list(STEP.iter_unpack(packet[RECEIPT.size:]))
        for iteration,sim,pre,begin,end,cpu_begin,cpu_end,post in rows:
            if not 0<pre<=begin<=end<=post<=received or not 0<cpu_begin<=cpu_end:
                raise ValueError(f'Invalid Gazebo timing order at iteration {iteration}')
            yield dict(iteration=iteration,sim_ns=sim,pre_ns=pre,
                       physics_start_ns=begin,physics_end_ns=end,post_ns=post,
                       physics_cpu_ns=cpu_end-cpu_begin,
                       collector_ns=received if iteration==rows[-1][0] else None)


def summarize_resources(scheduler, ticks_per_second):
    samples = [r for r in scheduler if 'processes' in r]
    if len(samples)<2:
        return {}
    start,end = samples[0],samples[-1]
    elapsed = end['wall_s']-start['wall_s']
    processes = {}
    for name, owners in start['processes'].items():
        final = end['processes'].get(name,{})
        common = owners.keys() & final.keys()
        delta = lambda field: sum(final[pid].get(field,0)-owners[pid].get(field,0) for pid in common)
        processes[name] = dict(cpu_percent_of_one_core=100*delta('cpu_ticks')/(ticks_per_second*elapsed),
                               peak_rss_kib=max(sum(p.get('VmRSS',0) for p in r['processes'].get(name,{}).values())
                                                for r in samples),
                               max_swap_kib=max(sum(p.get('VmSwap',0) for p in r['processes'].get(name,{}).values())
                                                for r in samples),
                               major_faults=delta('major_faults'),
                               voluntary_context_switches=delta('voluntary_ctxt_switches'),
                               involuntary_context_switches=delta('nonvoluntary_ctxt_switches'))
    threads = {}
    for tid, first in start['server_threads'].items():
        last = end['server_threads'].get(tid)
        if last is None:
            continue
        running,runnable,slices = (b-a for a,b in zip(first['schedstat'],last['schedstat'],strict=True))
        threads[tid] = dict(name=first['name'],cpu_percent_of_one_core=running/(elapsed*1e7),
                            runnable_wait_ms=runnable/1e6,scheduled_slices=slices,
                            context_switches=[b-a for a,b in zip(first['switches'],last['switches'],strict=True)])
    longest_sample_delay = max(b['wall_s']-a['wall_s'] for a,b in zip(scheduler,scheduler[1:]))
    return dict(processes=processes,server_threads=threads,
                min_mem_available_kib=min(r['memory']['MemAvailable'] for r in samples),
                peak_guest_swap_kib=max(r['memory']['SwapTotal']-r['memory']['SwapFree'] for r in samples),
                vmstat_delta={k:end['vmstat'][k]-v for k,v in start['vmstat'].items()},
                guest_steal_ticks=int(end['host_cpu'].split()[8])-int(start['host_cpu'].split()[8]),
                max_scheduler_sample_gap_ms=1000*longest_sample_delay,
                last_cpu_pressure=end['cpu_pressure'],last_memory_pressure=end['memory_pressure'])


def summarize_observer(records):
    samples = []
    for line in records:
        fields = line.split(maxsplit=10)
        received,source,sequence,sim,post,model_count,byte_count,iteration,pre,captured = map(int,fields[:10])
        if source!=3 or not 0<pre<=post<=captured<=received:
            raise ValueError('Unexpected same-iteration observer packet')
        samples.append((sequence,sim,post,captured,received))
    return dict(samples=len(samples),
                dropped=sum(max(0,b[0]-a[0]-1) for a,b in zip(samples,samples[1:])),
                callback_wall_ms=percentiles((finish-start)/1e6 for _,_,start,finish,_ in samples),
                wall_source_gap_ms=percentiles((b[2]-a[2])/1e6 for a,b in zip(samples,samples[1:])),
                producer_to_collector_ms=percentiles((received-start)/1e6 for _,_,start,_,received in samples))


def summarize_guest_clock(records):
    header=next(records).split()
    points=[dict(zip(header,map(int,line.split()),strict=True)) for line in records]
    gaps=[]
    for a,b in zip(points,points[1:]):
        wall=b['mono_ns']-a['mono_ns']
        gaps.append(dict(wall_ms=wall/1e6,ending_monotonic_s=b['mono_ns']/1e9,
                         raw_ms=(b['raw_ns']-a['raw_ns'])/1e6,
                         boot_ms=(b['boot_ns']-a['boot_ns'])/1e6,
                         cpu_ms=(b['thread_cpu_ns']-a['thread_cpu_ns'])/1e6))
    gaps.sort(key=lambda row:row['wall_ms'],reverse=True)
    return dict(samples=len(points),gap_ms=percentiles(row['wall_ms'] for row in gaps),
                over_100ms=sum(row['wall_ms']>100 for row in gaps),worst=gaps[:15])


def summarize_waits(records):
    result=[]
    for line in records:
        received,pid,begin,end,kind,*frames=line.split()
        result.append(dict(pid=int(pid),start_s=int(begin)/1e9,end_s=int(end)/1e9,
                           wall_ms=(int(end)-int(begin))/1e6,receipt_s=int(received)/1e9,
                           kind=kind,stack=frames))
    result.sort(key=lambda row:row['wall_ms'],reverse=True)
    return result


def analyze(rows, scheduler=None):
    if len(rows)<2:
        raise ValueError('At least two phase samples are required')
    groups = {k:[] for k in ('pre_to_physics','physics_wall','physics_cpu','physics_off_cpu',
                             'physics_end_to_post','post_to_next_pre','step_interval','socket_delivery')}
    slow = []
    lost = 0
    for prior,row in zip(rows,rows[1:]):
        before = row['physics_start_ns']-row['pre_ns']
        update = row['physics_end_ns']-row['physics_start_ns']
        after = row['post_ns']-row['physics_end_ns']
        elapsed_cpu = row['physics_cpu_ns']
        for key,value in (('pre_to_physics',before),('physics_wall',update),
                          ('physics_cpu',elapsed_cpu),('physics_off_cpu',max(0,update-elapsed_cpu)),
                          ('physics_end_to_post',after)):
            groups[key].append(value/1e6)
        if row['collector_ns'] is not None:
            groups['socket_delivery'].append((row['collector_ns']-row['post_ns'])/1e6)
        jump = row['iteration']-prior['iteration']
        if jump<1 or row['sim_ns']<=prior['sim_ns']:
            raise ValueError('Physics iteration or simulation time regressed')
        if jump!=1:
            lost += jump-1
            continue
        phases = {'post_to_next_pre':row['pre_ns']-prior['post_ns'],
                  'pre_to_physics':before,'physics_wall':update,'physics_end_to_post':after}
        interval = row['post_ns']-prior['post_ns']
        groups['step_interval'].append(interval/1e6)
        groups['post_to_next_pre'].append(phases['post_to_next_pre']/1e6)
        if interval>=20_000_000:
            slow.append(dict(iteration=row['iteration'],sim_ms=row['sim_ns']/1e6,
                             previous_post_s=prior['post_ns']/1e9,post_s=row['post_ns']/1e9,
                             wall_ms=interval/1e6,cpu_inside_physics_ms=elapsed_cpu/1e6,
                             dominant=max(phases,key=phases.get),
                             phase_ms={key:value/1e6 for key,value in phases.items()}))
    slow.sort(key=lambda row:row['wall_ms'],reverse=True)
    if scheduler:
        stamps = [r['wall_s'] for r in scheduler]
        for row in slow[:30]:
            i = bisect_left(stamps,row['previous_post_s'])
            j = bisect_right(stamps,row['post_s'])
            row['main_thread_samples'] = [
                dict(wall_s=r['wall_s'],state=r['state'],wait=r['wait_channel'],
                     cpu=r['cpu'],runtime_ns=r['schedstat'][0],runnable_wait_ns=r['schedstat'][1])
                for r in scheduler[max(0,i-1):j+1]]
    first,last = rows[0],rows[-1]
    return dict(samples=len(rows),lost_iterations=lost,
                duration_s=(last['post_ns']-first['post_ns'])/1e9,
                rtf=(last['sim_ns']-first['sim_ns'])/(last['post_ns']-first['post_ns']),
                phases_ms={key:percentiles(values) for key,values in groups.items()},
                gaps_over_100ms=sum(row['wall_ms']>100 for row in slow),
                max_10_step_gap_ms=max(((rows[i]['post_ns']-rows[i-10]['post_ns'])/1e6
                                       for i in range(10,len(rows))
                                       if rows[i]['iteration']-rows[i-10]['iteration']==10),default=None),
                slow_steps=slow)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('capture',type=Path)
    cli.add_argument('--scheduler',type=Path)
    cli.add_argument('--native-ros',type=Path)
    cli.add_argument('--observer',type=Path)
    cli.add_argument('--guest-clock',type=Path)
    cli.add_argument('--waits',type=Path)
    args=cli.parse_args()
    schedule = None
    if args.scheduler:
        with args.scheduler.open() as stream:
            header=json.loads(next(stream))
            schedule=[r for r in map(json.loads,stream) if 'wall_s' in r]
    with args.capture.open('rb') as stream:
        result=analyze(list(samples(stream)),schedule)
    if args.native_ros:
        with args.native_ros.open() as stream:
            result['native_ros']=summarize_ros(stream,())
    if args.scheduler:
        result['resources']=summarize_resources(schedule,header['ticks_per_second'])
    if args.observer:
        with args.observer.open() as stream:
            result['observer']=summarize_observer(stream)
    if args.guest_clock:
        with args.guest_clock.open() as stream:
            result['guest_clock']=summarize_guest_clock(stream)
    if args.waits:
        with args.waits.open() as stream:
            result['waits']=summarize_waits(stream)
    print(json.dumps(result,indent=2))
