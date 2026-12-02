"""Run one qualifying cycle or the resumable 20-sample batch."""
import argparse,csv,gc,json,math,os,threading,time
from copy import deepcopy
from pathlib import Path
import numpy as np
import rclpy
from gz.transport import Node as GazeboNode
import one_cycle as w
from freshness import finite_slow
from memory_watch import MemoryWatch, processes

HERE=Path(__file__).resolve().parent
CSV=HERE/'trials.csv';PROGRESS=HERE/'progress.json';SUMMARY=HERE/'summary.json'
FIELDS=['trial','color','pick_x_m','pick_y_m','outcome','failure','first_lift_mm','total_lift_mm',
        'release_error_mm','final_bin_relative_xyz_m','saved_start_error_rad','hold_duration_s',
        'joint1_release_rad','joint1_limit_margin_deg','wall_time_s','memory_before_mib',
        'memory_after_mib','runner_rss_before_mib','runner_rss_after_mib',
        'planning_wall_s','process_rss_after_mib','stage_details','set_pose_events','recovery']

def available_mib():
    return next(int(line.split()[1])/1024 for line in Path('/proc/meminfo').read_text().splitlines()
                if line.startswith('MemAvailable:'))

def runner_rss_mib():
    return next(int(line.split()[1])/1024 for line in Path('/proc/self/status').read_text().splitlines()
                if line.startswith('VmRSS:'))

def boundary_diagnostics():
    """Small, comparable process counters; RSS includes native allocations."""
    gc.collect()
    objects=gc.get_objects()
    counts={name:sum(type(obj).__name__==name for obj in objects)
            for name in ('OneCycle','FeedbackMonitor','PlanNode','PoseTrace')}
    return {'rss_mib':runner_rss_mib(),'threads':len(threading.enumerate()),
            'fds':len(list(Path('/proc/self/fd').iterdir())),
            'tracked_objects':len(objects),'important_objects':counts,
            'children':[row for row in processes() if row['ppid']==os.getpid()]}

def sustained_growth(values):
    return len(values)>=4 and all(b-a>=10. for a,b in zip(values[-4:],values[-3:]))

def wilson(success,total):
    if total==0:return None
    z=1.959963984540054;p=success/total;den=1+z*z/total
    mid=(p+z*z/(2*total))/den
    half=z*math.sqrt(p*(1-p)/total+z*z/(4*total*total))/den
    return [max(0.,mid-half),min(1.,mid+half)]

def atomic(path,value):
    tmp=path.with_suffix(path.suffix+'.tmp')
    with tmp.open('w') as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    os.replace(tmp,path)

def classify(error):
    text=str(error).lower()
    if isinstance(error,w.candidate_planner.PlanningExhausted):return 'ABORTED'
    if isinstance(error,w.PreMotionPathRejected):return 'ABORTED'
    if text.startswith('pickup planning exhausted three attempts:'):return 'ABORTED'
    if any(s in text for s in ('stall','collision','controller error','joint 1','joint_1',
                               'arm moved more','exceeded 0.02 rad','memory below','memory is below')):
        return None
    if 'stationary arm feedback remained stale' in text:return 'ABORTED'
    if any(s in text for s in ('cylinder departed the monitored attachment',
                                'cylinder failed first lift',
                                'cylinder did not settle in the correct bin',
                                'grasp did not stabilize within',
                                'cylinder moved 0.5 mm or more in xy during closure',
                                'cylinder not seated during grasp stabilization')):return 'FAILED'
    return None

def summary(rows, records_dir=None):
    counts={k:sum(r['outcome']==k for r in rows) for k in ('SUCCESS','FAILED','ABORTED')}
    by_color={color:{'attempted':sum(r['color']==color for r in rows),
                     'successful':sum(r['color']==color and r['outcome']=='SUCCESS' for r in rows)}
              for color in ('red','green','blue')}
    release=[float(r['release_error_mm']) for r in rows if r.get('release_error_mm') not in ('',None)]
    physical=[]
    for row in rows:
        outcome=row['outcome']
        path=(records_dir/f'trial_{int(row["trial"]):02}.json') if records_dir else None
        details=json.loads(path.read_text()) if path and path.exists() else {}
        if details.get('drop',{}).get('contained') is True or outcome=='SUCCESS':result='SUCCESS'
        elif outcome=='FAILED':result='FAILED'
        else:result='UNKNOWN'
        physical.append({'trial':int(row['trial']),'outcome':result,
                         'reset_complete':outcome=='SUCCESS'})
    physical_success=sum(item['outcome']=='SUCCESS' for item in physical)
    physical_failed=sum(item['outcome']=='FAILED' for item in physical)
    determinate=physical_success+physical_failed
    return {'completed':len(rows),'successful':counts['SUCCESS'],'FAILED':counts['FAILED'],
            'ABORTED':counts['ABORTED'],'sorting_wilson_95':wilson(counts['SUCCESS'],len(rows)),
            'physical_determinate':determinate,
            'physical_successful':physical_success,'physical_failed':physical_failed,
            'physical_unknown':len(rows)-determinate,
            'physical_success_rate':physical_success/determinate if determinate else None,
            'physical_wilson_95':wilson(physical_success,determinate),
            'physical_outcomes':physical,
            'by_color':by_color,'release_error_mean_mm':sum(release)/len(release) if release else None,
            'release_error_max_mm':max(release) if release else None}

def record(row):
    exists=CSV.exists()
    if exists:
        with CSV.open(newline='') as f:
            previous=list(csv.DictReader(f))
        w.require(all(int(item['trial']) != int(row['trial']) for item in previous),
                  'Trial already recorded; reconcile progress before resuming')
    with CSV.open('a',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=FIELDS,lineterminator='\n')
        if not exists:writer.writeheader()
        writer.writerow(row);f.flush();os.fsync(f.fileno())
    with CSV.open(newline='') as f: rows=list(csv.DictReader(f))
    atomic(SUMMARY,summary(rows,CSV.parent))

def recover(cycle):
    """Revalidate stationary state, open, staged return, and next-sample reset."""
    cycle.phase='automatic recovery preflight'
    snap=cycle.feedback.snapshot();now=time.monotonic()
    w.require(all(now-snap.get(k,0)<=1. for k in ('arm_stamp','joint_stamp','gripper_stamp')),
              'Cannot recover safely without fresh arm and gripper feedback')
    w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),
              'Cannot recover before the arm is stationary')
    controls=w.controller_states(cycle.node)
    w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive during recovery')
    cycle.feedback_error=None;cycle.check_pose_feed()
    cycle.held_gripper_target=None
    scene=cycle.sync(cycle.cylinder_pose());arm,grip=cycle.joints(scene)
    opening=w.drop.ContactCheck(w.p.local_scene(scene,cycle.preview.model))
    for finger in ('finger_1','finger_2'):
        opening.local.allowed_collision_matrix.set_entry(finger,cycle.cylinder_id,True)
    if max(abs(grip))>.002:
        scene=cycle.execute('automatic recovery opening',cycle.grip_path(scene,1.),scene,collision=opening)
    scene=cycle.sync(cycle.cylinder_pose());arm,_=cycle.joints(scene)
    if max(abs(arm-w.c.reset.INITIAL))>.002:
        cycle.staged_return(scene)
    cycle.respawn_next();return 'recovered and next sample verified'

def enforce_recovery_limit_at_boundary(state):
    if state.get('automatic_recoveries',0)>=11:
        state['stopped']='Eleven automatic recoveries used; holding before next sample'
        atomic(PROGRESS,state)
        raise RuntimeError(state['stopped'])


def reserve_recovery():
    """Persist the batch-wide count before attempting recovery, including qualification."""
    state = (json.loads(PROGRESS.read_text()) if PROGRESS.exists() else
             {'next_sample':1,'automatic_recoveries':0,'in_progress':None})
    w.require(state.get('automatic_recoveries',0) < 11,
              'Eleven automatic recoveries already used; holding still')
    state['automatic_recoveries'] = state.get('automatic_recoveries',0) + 1
    atomic(PROGRESS,state)

def run_one(index,qualifying=False):
    out=HERE/('qualifying_cycle.json' if qualifying else f'trial_{index+1:02}.json')
    if out.exists():raise RuntimeError(f'Refusing to rerun existing {out.name}')
    memory_before=available_mib()
    boundary_before=boundary_diagnostics()
    rss_before=runner_rss_mib()
    w.available_memory()
    phase={'name':'preflight'}
    watch=MemoryWatch(HERE/'memory_samples.jsonl',lambda: phase['name'])
    watch.start()
    try:
        node=w.PlanNode();node.memory_watch=watch
        watch.check()
    except BaseException:
        watch.close()
        raise
    cycle=None;started=time.monotonic();error=None;recovery=None
    try:
        state=json.loads(PROGRESS.read_text()) if PROGRESS.exists() else {}
        identity=state.get('current_identity')
        w.require(identity and identity.startswith('sorting_cylinder_20261129_'),
                  'No persisted unique cylinder identity for this sample')
        cycle=w.OneCycle(node,GazeboNode(),out,w.load(),index,reset_to_same_sample=qualifying,
                         cylinder_id=identity)
        watch.phase=lambda:cycle.phase
        cycle.record.update(sample_index=index+1,cylinder_identity=identity,qualifying=qualifying,memory_before_mib=memory_before,
                            boundary_before=boundary_before,
                            runner_rss_before_mib=rss_before,
                            actual_pick_xyz_m=w.xyz(cycle.models[cycle.cylinder_id]))
        cycle.run()
        if cycle.record.get('complete'):outcome='SUCCESS'
        elif cycle.record.get('failed_first_lift') and cycle.record.get('recovery_complete'):outcome='FAILED'
        else:raise RuntimeError('Cycle ended without a verified result')
        if outcome=='FAILED':recovery='failed first lift; built-in recovery completed' if cycle.record.get('recovery_complete') else None
    except BaseException as exc:
        error=str(exc) or type(exc).__name__;outcome=classify(exc)
        if cycle is not None:
            cycle.record['stop_reason']=error;cycle.save()
        if cycle is None or outcome is None:raise
        try:
            reserve_recovery()
            recovery=recover(cycle)
        except BaseException as recovery_error:
            cycle.record['automatic_recovery_error']=str(recovery_error);cycle.save()
            raise RuntimeError(f'{error}; automatic recovery stopped: {recovery_error}') from recovery_error
    finally:
        if cycle is not None:
            with watch.lock:
                processes=(watch.last or {}).get('relevant_processes',[])
                rss_after={str(item['pid']):{'rss_mib':item['rss_kib']/1024,
                                          'command':item['command']} for item in processes}
            cycle.record.update(wall_time_s=time.monotonic()-started,memory_after_mib=available_mib(),
                                runner_rss_after_mib=runner_rss_mib(),process_rss_after=rss_after)
            cycle.save();cycle.close()
        watch.phase=lambda:'closed'
        node.destroy_node();watch.close()
    rec=cycle.record;sample=cycle.pick;drop=rec.get('drop',{})
    release=next((s for s in rec['stages'] if s['stage']=='free-space carry' and s.get('success')),None)
    angle=release['endpoint_target_rad'][0] if release else None
    relative=([v-base for v,base in zip(drop['final_xyz_m'],cycle.destination.xyz,strict=True)]
              if 'final_xyz_m' in drop else None)
    observed_pick=rec['actual_pick_xyz_m']
    row={'trial':index+1,'color':sample.color,'pick_x_m':observed_pick[0],'pick_y_m':observed_pick[1],
         'outcome':outcome,'failure':error or ('first lift' if rec.get('failed_first_lift') else ''),
         'first_lift_mm':rec.get('first_lift_mm'),'total_lift_mm':rec.get('total_lift_mm'),
         'release_error_mm':rec.get('release_error_mm'),'final_bin_relative_xyz_m':json.dumps(relative),
         'saved_start_error_rad':rec.get('saved_start_error_rad'),'hold_duration_s':rec.get('hold_duration_s'),
         'joint1_release_rad':angle,'joint1_limit_margin_deg':math.degrees(1.5708-abs(angle)) if angle is not None else None,
         'wall_time_s':rec['wall_time_s'],'stage_details':json.dumps(rec['stages']),
         'memory_before_mib':rec.get('memory_before_mib'),'memory_after_mib':rec.get('memory_after_mib'),
         'runner_rss_before_mib':rec.get('runner_rss_before_mib'),
         'runner_rss_after_mib':rec.get('runner_rss_after_mib'),
         'planning_wall_s':json.dumps(rec.get('planning_wall_s',{})),
         'process_rss_after_mib':json.dumps(rec.get('process_rss_after',{})),
         'set_pose_events':json.dumps(rec.get('set_pose_events',[])),'recovery':recovery or ''}
    return row

def main(qualify,max_trials=5):
    w.require(1<=max_trials<=5,'Runner session must contain at most five trials')
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    try:
        if qualify:
            w.require(w.INSTANCE_RESET_READY,'Unique-instance reset is not validated; no cycle may start')
            row=run_one(0,True);atomic(HERE/'qualifying_summary.json',row)
            print(json.dumps(row,indent=2),flush=True);return
        qualifying=json.loads((HERE/'qualifying_summary.json').read_text())
        w.require(w.INSTANCE_RESET_READY,'Unique-instance reset is not validated; no trial may start')
        w.require(qualifying['outcome']=='SUCCESS','Qualifying cycle did not succeed')
        if PROGRESS.exists():
            state=json.loads(PROGRESS.read_text())
            w.require(not state.get('in_progress'),'Interrupted trial requires state reconciliation before resuming')
            w.require(not state.get('stopped'),'Stopped batch requires review and approval before resuming')
        else:state={'next_sample':1,'automatic_recoveries':0,'in_progress':None}
        if CSV.exists():
            with CSV.open(newline='') as f:recorded=[int(row['trial']) for row in csv.DictReader(f)]
            w.require(recorded == list(range(1,state['next_sample'])),
                      'Trial CSV and progress disagree; reconcile before resuming')
        else:
            w.require(state['next_sample']==1,'Trial CSV missing for saved progress')
        session_start=state['next_sample']
        state['runner_sessions']=state.get('runner_sessions',1)+1
        atomic(PROGRESS,state)
        for sample in range(session_start,min(21,session_start+max_trials)):
            state['in_progress']=sample;atomic(PROGRESS,state)
            try:row=run_one(sample-1)
            except BaseException as error:
                sampler=w.SortingSampler(w.load()['baskets'])
                for _ in range(sample):pick=sampler.draw()
                trial_file=HERE/f'trial_{sample:02}.json'
                rec=json.loads(trial_file.read_text()) if trial_file.exists() else {}
                failure=classify(error)
                row={'trial':sample,'color':pick.color,'pick_x_m':pick.x,'pick_y_m':pick.y,
                     'outcome':failure or 'ABORTED','failure':str(error),
                     'first_lift_mm':rec.get('first_lift_mm'),'total_lift_mm':rec.get('total_lift_mm'),
                     'release_error_mm':rec.get('release_error_mm'),
                     'final_bin_relative_xyz_m':json.dumps(rec.get('drop',{})),
                     'saved_start_error_rad':rec.get('saved_start_error_rad'),
                     'hold_duration_s':rec.get('hold_duration_s'),'wall_time_s':rec.get('wall_time_s'),
                     'memory_before_mib':rec.get('memory_before_mib'),'memory_after_mib':rec.get('memory_after_mib'),
                     'runner_rss_before_mib':rec.get('runner_rss_before_mib'),
                     'runner_rss_after_mib':rec.get('runner_rss_after_mib'),
                     'planning_wall_s':json.dumps(rec.get('planning_wall_s',{})),
                     'process_rss_after_mib':json.dumps(rec.get('process_rss_after',{})),
                     'stage_details':json.dumps(rec.get('stages',[])),
                     'set_pose_events':json.dumps(rec.get('set_pose_events',[])),'recovery':'not completed'}
                record(row)
                state=json.loads(PROGRESS.read_text()) if PROGRESS.exists() else state
                state.update(in_progress=None,next_sample=sample+1,stopped=str(error) or type(error).__name__);atomic(PROGRESS,state)
                raise
            record(row)
            diagnostic={'trial':sample,'after_cleanup':boundary_diagnostics()}
            with (HERE/'boundary_diagnostics.jsonl').open('a') as stream:
                stream.write(json.dumps(diagnostic,allow_nan=False)+'\n');stream.flush();os.fsync(stream.fileno())
            state=json.loads(PROGRESS.read_text()) if PROGRESS.exists() else state
            trial=json.loads((HERE/f'trial_{sample:02}.json').read_text())
            next_sample=trial.get('next_sample')
            state.update(next_sample=sample+1,in_progress=None,
                         current_identity=next_sample.get('identity') if next_sample else None)
            atomic(PROGRESS,state)
            print('Trial completed:',json.dumps({k:row[k] for k in ('trial','color','outcome','failure','wall_time_s')}),flush=True)
            enforce_recovery_limit_at_boundary(state)
            with CSV.open(newline='') as stream:
                history=[item for item in csv.DictReader(stream) if int(item['trial'])>=session_start]
            rss=[float(item['runner_rss_after_mib']) for item in history if item.get('runner_rss_after_mib')]
            growth=None
            if sustained_growth(rss):
                growth='Runner RSS grew by at least 10 MiB in each of three consecutive trials'
            if len(history)>=4:
                snapshots=[json.loads(item.get('process_rss_after_mib') or '{}') for item in history[-4:]]
                for pid in set.intersection(*(set(s) for s in snapshots)):
                    values=[s[pid]['rss_mib'] for s in snapshots]
                    if sustained_growth(values):
                        growth=f'PID {pid} ({snapshots[-1][pid]["command"]}) RSS grew from {values[0]:.1f} to {values[-1]:.1f} MiB across three trials'
                        break
            if growth:
                state['stopped']=growth
                atomic(PROGRESS,state)
                raise RuntimeError(state['stopped']+'; holding before the next trial')
    finally:rclpy.shutdown()
if __name__=='__main__':
    ap=argparse.ArgumentParser();g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--qualify',action='store_true');g.add_argument('--batch',action='store_true')
    g.add_argument('--boundary-only',action='store_true')
    ap.add_argument('--max-trials',type=int,default=5)
    args=ap.parse_args()
    if args.boundary_only:
        import boundary_probe
        boundary_probe.main()
    else:main(args.qualify,args.max_trials)
