"""Summarize passive telemetry without starting the simulator."""

import argparse
from bisect import bisect_left
from collections import defaultdict
import json
import math
from pathlib import Path


def percentiles(values):
    values = sorted(values)
    if not values:
        return {}
    return {label:values[math.ceil(q*len(values))-1] for label,q in
            (('p50',.50),('p95',.95),('p99',.99),('maximum',1.))}


def summarize(rows):
    streams = defaultdict(list)
    for row in rows:
        streams[str(row['source'])].append(row)
    result = {'sample_errors': streams.get('parse_error',[])}
    physics = streams.get('3',[])
    exact = {round(row['sim_s']*1e9):row for row in physics}
    phases = sorted(exact)
    for source, records in streams.items():
        if 'sequence' not in records[0] or len(records)<2:
            continue
        sim = [(r['sim_ns'] if 'sim_ns' in r else round(r['sim_s']*1e9)) for r in records]
        callback = [r.get('producer_s',r['received_s']) for r in records]
        arrival = [r['received_s'] for r in records]
        sim_s = (sim[-1]-sim[0])*1e-9
        seconds = callback[-1]-callback[0]
        gaps = [1000*(b-a) for a,b in zip(callback,callback[1:])]
        worst = max(range(len(gaps)),key=gaps.__getitem__)
        counts = dict(records=len(records), sequence_gap_count=sum(
            max(0,b['sequence']-a['sequence']-1) for a,b in zip(records,records[1:])),
            nonincreasing_sim_time=sum(b<=a for a,b in zip(sim,sim[1:])),
            hz_per_wall_s=(len(records)-1)/seconds if seconds>0 else None,
            hz_per_sim_s=(len(records)-1)/sim_s if sim_s>0 else None,
            wall_callback_gap_ms=percentiles(gaps), maximum_gap_from_sim_s=sim[worst]*1e-9,
            maximum_gap_to_sim_s=sim[worst+1]*1e-9,
            callback_to_collector_ms=percentiles(1000*(a-b) for a,b in zip(arrival,callback)),
            maximum_sim_gap_ms=max(b-a for a,b in zip(sim,sim[1:]))*1e-6)
        if 'published_entities' in records[0]:
            counts.update(entities=max(row['published_entities'] for row in records),
                          payload_bytes=max(row['published_bytes'] for row in records))
        if source=='3':
            counts.update(rtf=sim_s/seconds, joint_counts=sorted({len(row['joints']) for row in records}),
                          model_counts=sorted({len(row['models']) for row in records}),
                          pre_to_post_ms=percentiles((r['producer_s']-r['pre_s'])*1000 for r in records),
                          post_collect_ms=percentiles((r['collected_s']-r['producer_s'])*1000 for r in records))
        elif exact:
            deltas=[]
            for stamp, received in zip(sim,callback):
                if stamp in exact:
                    source_time=exact[stamp]['producer_s']
                else:
                    index = bisect_left(phases,stamp)
                    if not 0<index<len(phases) or phases[index]-phases[index-1]>20_000_000:
                        continue
                    x,y=phases[index-1:index+1]
                    left,right=exact[x]['producer_s'],exact[y]['producer_s']
                    if right-left>.025:
                        continue
                    source_time=left+(right-left)*(stamp-x)/(y-x)
                deltas.append((received-source_time)*1000)
            counts.update(physics_to_callback_estimate_ms=percentiles(deltas),
                          physics_samples_used=len(deltas))
        result[source] = counts
    if 'system' in streams:
        system = streams['system']
        begin,end = system[0],system[-1]
        elapsed = end['received_s']-begin['received_s']
        result['system'] = dict(
            cpu_pct_of_one_core={name:100*(end['ticks'][name]-ticks)/
                                (elapsed*end['clock_ticks_per_s'])
                                for name,ticks in begin['ticks'].items() if name in end['ticks']},
            min_available_kib=min(row['mem_available_kib'] for row in system),
            max_leader_rss_kib={name:max(row['processes'].get(name,{}).get('VmRSS',0) for row in system)
                                for name in begin['processes']},
            last_cpu_pressure=end['cpu_pressure'])
    for external, internal in (('0','4'),('1','5')):
        if not streams.get(internal):
            continue
        local = {round(row['sim_s']*1e9):row['producer_s'] for row in streams[internal]}
        elapsed = [(row['producer_s']-local[stamp])*1000 for row in streams[external]
                   if (stamp:=round(row['sim_s']*1e9)) in local]
        result[f'{internal}_to_{external}'] = dict(common_stamps=len(elapsed),
                                                  local_to_external_callback_ms=percentiles(elapsed))
    return result


def summarize_ros(lines, python_rows):
    by_topic = defaultdict(list)
    names = next(lines).split()
    partial = 0
    for line in lines:
        if not line.endswith('\n'):
            partial += 1
            continue
        topic,*values = line.split()
        by_topic[topic].append(dict(zip(names[1:],map(int,values),strict=True)))
    own = defaultdict(dict)
    for row in python_rows:
        if 'sim_ns' in row:
            own[row['source']].setdefault(row['sim_ns'],row['received_s'])
    result = {'discarded_unterminated_records':partial}
    for name, rows in by_topic.items():
        progress = [r for index,r in enumerate(rows) if index==0 or r['sim_ns']>rows[index-1]['sim_ns']]
        mid = [r for r in progress if 0<r['dds_source_ns']<=r['dds_receive_ns']<=r['callback_realtime_ns']]
        gaps = [(b['callback_mono_ns']-a['callback_mono_ns'],a,b)
                for a,b in zip(progress,progress[1:])]
        if not gaps:
            continue
        elapsed,a,b = max(gaps,key=lambda gap:gap[0])
        result[name] = dict(samples=len(rows),advancing=len(progress),time_metadata_samples=len(mid),
            native_callback_gap_ms=percentiles(gap*1e-6 for gap,_,_ in gaps),
            source_to_dds_receive_ms=percentiles((r['dds_receive_ns']-r['dds_source_ns'])*1e-6 for r in mid),
            dds_receive_to_cpp_callback_ms=percentiles((r['callback_realtime_ns']-r['dds_receive_ns'])*1e-6 for r in mid),
            cpp_to_python_callback_ms=percentiles(
                (own[name][r['sim_ns']]-r['callback_mono_ns']*1e-9)*1000 for r in progress if r['sim_ns'] in own[name]),
            worst_progress_gap=dict(elapsed_ms=elapsed*1e-6,first=a,second=b))
    return result


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('trace',type=Path)
    cli.add_argument('--native-ros',type=Path)
    args = cli.parse_args()
    with args.trace.open() as data:
        result = summarize(map(json.loads,data))
    if args.native_ros:
        with args.native_ros.open() as native, args.trace.open() as data:
            result['native_ros'] = summarize_ros(native,map(json.loads,data))
    print(json.dumps(result,indent=2))
