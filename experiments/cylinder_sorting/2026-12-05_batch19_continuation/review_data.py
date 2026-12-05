"""Summarize both chronological Batch 19 segments without modifying their journals."""
import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import tarfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
ORIGINAL = HERE.parent/'2026-12-04_batch19'
RUN = ROOT/'log'/'batch19-continuation'
FROZEN_PROFILE_REVISION = '230a1bd9256f392d03bfdb652db1c6b9ca330b62'
CONTINUATION_CHECKOUT = 'ffdd5e5e3a3569f7f96f12a1001ba97e13ea2bf2'
sys.path.insert(0, str(ORIGINAL))
from summarize import events, read, summarize, trial_metrics


def original_rows():
    with (ORIGINAL/'presentation/trials.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for key in ('cycle_wall_s','cycle_sim_s','peak_arm_tracking_rad','peak_arm_speed_rad_s'):
            row[key] = float(row[key]) if row[key] else None
        row['uninterrupted_success'] = row['uninterrupted_success']=='True'
    return rows


def csv_out(path, rows):
    with path.open('w',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def span(start, end):
    def timestamp(value):
        return datetime.fromtimestamp(value,timezone.utc).isoformat(timespec='seconds') if value else None
    return {'start_utc':timestamp(start),'end_utc':timestamp(end),
            'elapsed_s':end-start if start and end else None}


def timeline(old, current, journal):
    setup = old('run/setup.memory.jsonl')[0]['wall_unix_s']
    old_journal = old('run/events.jsonl')
    original_end = next(row['wall_unix_s'] for row in reversed(old_journal)
                        if row['event']=='return_recovery_failed')
    configuration = read(RUN/'configuration.json',{})
    start = None
    if configuration.get('guard_session'):
        stamp = configuration['guard_session'].split('-')[0]
        start = datetime.strptime(stamp,'%Y%m%dT%H%M%SZ').replace(tzinfo=timezone.utc).timestamp()
    finishes = [read(path)['finished_wall_unix_s'] for path in RUN.glob('result_*.json')]
    end = max(finishes,default=0) or None
    terminal = read(RUN/'terminal_snapshot.json', {})
    end = max(end or 0, terminal.get('wall_unix_s',0)) or None
    verified = next((event['wall_unix_s'] for event in journal
                     if event['event']=='operator_reinitialization_verified'),None)
    restart_reserved = next(row['wall_unix_s'] for row in old_journal if row['event']=='recovery_reserved')
    restart_verified = next(row['wall_unix_s'] for row in old_journal if row['event']=='recovery_complete')
    recovery4_reserved = next(row['wall_unix_s'] for row in old_journal
                              if row['event']=='return_recovery_reserved')
    recovery4_last_sample = old('run/return_recovery_09.memory.jsonl')[-1]['wall_unix_s']
    timings = {
        'total_campaign_elapsed_including_gap':span(setup,end or original_end),
        'original_segment':span(setup,original_end),
        'operator_review_and_stopped_gap':span(original_end,start),
        'continuation_segment':span(start,end),
        'operator_reinitialization':span(start,verified),
        'automatic_recovery_1_reservation_to_verified':span(restart_reserved,restart_verified),
        'automatic_recovery_4_reservation_to_last_worker_sample':span(recovery4_reserved,recovery4_last_sample),
        'automatic_recovery_4_reservation_to_logged_stop':span(recovery4_reserved,original_end),
    }
    partial = []
    for number in (6,7, *range(10,21)):
        if number < 10:
            result = old(f'run/result_{number:02}.json')[0]
            trace = old(f'run/trial_{number:02}.trace.jsonl')
            memory = old(f'run/trial_{number:02}.memory.jsonl')
        else:
            result = read(RUN/f'result_{number:02}.json')
            trace = events(RUN/f'trial_{number:02}.trace.jsonl')
            memory = events(RUN/f'trial_{number:02}.memory.jsonl')
        if not result or not result.get('recovery'):
            continue
        markers = [row['wall_unix_s'] for row in [*memory,*trace]
                   if row.get('phase') in ('automatic recovery preflight','scene reset preflight')]
        if markers:
            partial.append({'trial':number, **span(min(markers),result['finished_wall_unix_s'])})
    timings['other_automatic_recoveries_observed_lower_bounds'] = partial
    timings['minimum_observed_automatic_recovery_downtime_s'] = (
        (restart_verified-restart_reserved) + (recovery4_last_sample-recovery4_reserved)
        + sum(row['elapsed_s'] for row in partial))
    return timings


def write(output):
    output.mkdir(parents=True,exist_ok=True)
    historical = original_rows()
    journal = events(RUN/'events.jsonl')
    current = read(RUN/'progress.json',{})
    cached = {}
    rows = []
    original_failure = {1:'scene reset / next spawn acknowledgement', 6:'private pickup-and-carry planning',
                        7:'private pickup-and-carry planning', 9:'post-drop return planning before motion'}
    with (ORIGINAL/'presentation/batch19_samples.csv').open(newline='') as stream:
        manifest = list(csv.DictReader(stream))
    for index, scheduled in enumerate(manifest):
        number = index+1
        if index < 9:
            row = historical[index]
            row['failure_phase'] = original_failure.get(number,'')
            row['segment'] = 'original'
        else:
            row = trial_metrics(RUN, scheduled, cached, journal,
                                bool(read(RUN/'terminal_snapshot.json',{}).get('interrupted')))
            row['segment'] = 'operator-restarted continuation'
            reason=(row.get('reason') or '').lower()
            trace=events(RUN/f'trial_{number:02}.trace.jsonl')
            if row['outcome']=='ABORTED' or row['outcome']=='FAILED':
                if 'transit failed validation' in reason:
                    row['failure_phase']='transit planning validation'
                elif row['planning_result']=='REJECTED':
                    row['failure_phase']='private pickup-and-carry planning'
                else:
                    row['failure_phase']=('last recorded phase: '+str(trace[-1].get('phase'))) if trace else 'admission or approach'
            else:
                row['failure_phase']=''
        row['frozen_profile_revision'] = FROZEN_PROFILE_REVISION
        row['recorded_checkout_revision'] = (
            FROZEN_PROFILE_REVISION if number < 10 else CONTINUATION_CHECKOUT
        )
        row['fresh_reset_transport'] = number > 1
        rows.append(row)
    ordered = list(rows[0])
    rows = [{key:row.get(key) for key in ordered} for row in rows]
    csv_out(output/'trials.csv',rows)
    unattempted=[row for row in manifest if rows[int(row['trial'])-1]['outcome']=='UNATTEMPTED']
    if unattempted:
        csv_out(output/'unattempted.csv',unattempted)
    else:
        (output/'unattempted.csv').write_text(','.join(manifest[0])+'\n')
    def segment(group, progress):
        return summarize(group, progress)
    total = segment(rows,current)
    total['segments'] = {'original':segment(rows[:9],{'automatic_recoveries':4}),
                         'operator_restart':segment(rows[9:],current)}
    with tarfile.open(ORIGINAL/'evidence.tar.gz') as archive:
        def old(path):
            lines=archive.extractfile(path).read().decode().splitlines()
            return [json.loads(line) for line in lines] if path.endswith('.jsonl') else [json.loads('\n'.join(lines))]
        total['timing'] = timeline(old,current,journal)
    total['segments']['original']['automatic_recovery_uses_in_segment'] = 4
    total['segments']['operator_restart']['automatic_recovery_uses_in_segment'] = max(
        0,current.get('automatic_recoveries',4)-4)
    total['complete_under_180_s'] = sum(row['outcome']=='SUCCESS' and
                                      row['cycle_wall_s'] is not None and
                                      float(row['cycle_wall_s']) < 180 for row in rows)
    total['profile_revision'] = FROZEN_PROFILE_REVISION
    total['segments']['original']['recorded_checkout_revision'] = FROZEN_PROFILE_REVISION
    total['segments']['operator_restart']['recorded_checkout_revision'] = CONTINUATION_CHECKOUT
    total['protocol_amendment']='One operator reinitialization at sample 10; cumulative automatic-recovery cap six, with four inherited'
    (output/'summary.json').write_text(json.dumps(total,indent=2,allow_nan=False)+'\n')
    return total


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=HERE/'review')
    args=parser.parse_args()
    print(json.dumps(write(args.output),indent=2))
