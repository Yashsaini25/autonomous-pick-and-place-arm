"""Guarded stationary transport and deadline tests with the workstation readers."""

import argparse
from collections import deque
from dataclasses import replace
import json
import math
import os
from pathlib import Path
from threading import Lock
import time

from station import check_staged_scene, init_ros, pilot, verify_runtime, w
from carry_feedback import Arm, CarryFeedbackError, CarryWorker, SimulationClock
from pipeline_feedback import IsolatedTrace, verify_order
from restore_cylinder_scene import Object


def cpu_ticks(pids):
    result = {}
    for name,pid in pids.items():
        pending = [pid]
        ticks = 0
        while pending:
            current = pending.pop()
            try:
                proc = Path(f'/proc/{current}')
                stat = (proc/'stat').read_text().rsplit(')',1)[1].split()
                pending.extend(map(int,(proc/f'task/{current}/children').read_text().split()))
            except FileNotFoundError:
                continue
            ticks += int(stat[11])+int(stat[12])
        result[name] = ticks
    return result


def summary(values):
    values = sorted(values)
    if not values:
        return {}
    return {name: values[math.ceil(q*len(values))-1] for name,q in
            (('p50',.50),('p95',.95),('p99',.99),('max',1.))}


def statistics(rows):
    if len(rows)<2:
        return dict(pairs=len(rows))
    gaps = [1000*(b['pose_sim_s']-a['pose_sim_s']) for a,b in zip(rows,rows[1:])]
    count = 1+rows[-1]['sequence']-rows[0]['sequence']
    return dict(pairs=len(rows), observations=count, pairing_fraction=len(rows)/count,
                simulation_hz=1000*len(gaps)/sum(gaps), longest_pose_gap_ms=max(gaps),
                producer_to_parent_ms=summary([1000*(r['pose_received_monotonic_s']-
                                                     r['pose_producer_monotonic_s']) for r in rows]),
                producer_to_check_ms=summary([1000*(r['checked_monotonic_s']-
                                                    r['pose_producer_monotonic_s']) for r in rows]),
                arm_bracket_ms=summary([1000*(r['bracket_sim_s'][1]-r['bracket_sim_s'][0])
                                         for r in rows]),
                attachment_mm=summary([r['attachment_error_mm'] for r in rows]))


def verify_faults(sources, project, trace):
    outcomes = {}
    for mode in ('delayed','missing','out_of_order','slip'):
        injected = False

        def changed():
            arm, poses, full, clock = sources()
            if injected:
                if mode=='missing':
                    poses = ()
                elif mode=='out_of_order':
                    frame = trace.frames[1]
                    verify_order(frame,replace(frame,sequence=frame.sequence+1,sim_s=frame.sim_s-.01))
                elif mode=='delayed':
                    poses = (*poses[:-1],replace(poses[-1],producer_s=poses[-1].producer_s-.2))
                elif mode=='slip':
                    poses = tuple(replace(p,xyz=(p.xyz[0]+.005,*p.xyz[1:])) for p in poses)
            return arm,poses,full,clock

        with CarryWorker(changed,project) as worker:
            injected = True
            began = time.monotonic()
            deadline = began+.35
            while not worker.error and time.monotonic()<deadline:
                time.sleep(.005)
            outcomes[mode] = dict(error=worker.error, elapsed_ms=1000*(time.monotonic()-began),
                                  failure_context=worker.failure_context)
            expected = dict(delayed='100 ms wall freshness',missing='100 ms wall freshness',
                            out_of_order='out-of-order',slip='more than 4 mm')[mode]
            w.require(worker.error is not None and expected in worker.error,
                      f'Fault injection did not produce the expected {mode} rejection')
    return outcomes


def benchmark(layout, output, duration):
    items = json.loads(layout.read_text())['objects']
    specs = [Object(**entry) for entry in items]
    fixture_ids = {item.name for item in specs if not item.cylinder}
    cylinder_ids = {item.name for item in specs if item.cylinder}
    identity = next(item.name for item in specs if item.cylinder)
    arm = deque(maxlen=128)
    lock = Lock()

    def joints(message):
        values = dict(zip(message.joint_names,message.feedback.positions))
        if set(values)!=set(w.p.ARM):
            return
        stamp = message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        with lock:
            if not arm or stamp>arm[-1].sim_s:
                arm.append(Arm(stamp,time.monotonic(),tuple(values[n] for n in w.p.ARM)))

    init_ros()
    node = w.PlanNode()
    feedback = trace = worker = None
    started = None
    data = {}
    try:
        guard = verify_runtime(node)
        start_poses = check_staged_scene(node,w.GazeboNode(),specs)
        feedback = pilot.FeedbackMonitor(joints,lambda:'stationary pipeline probe',
                                         output.with_suffix('.feedback.jsonl'))
        clock = SimulationClock(feedback.node)
        feedback.wait_initial()
        w.require(all(pilot.finite_slow(feedback.snapshot().get(key)) for key in
                      ('joint_velocity','command_velocity','measured_velocity')),
                  'Stationary pipeline test requires independent stillness')
        stationary = node.scene()
        _, kin = w.c.held.load_models(node.call,stationary.robot_state)
        values = w.p.joint_values(stationary.robot_state)
        grip = tuple(values[n] for n in w.p.GRIPPER)
        relation = w.p.np.linalg.inv(kin.transforms(values)[w.c.held.TOOL_LINK])
        relation = relation @ (*w.xyz(start_poses[identity]),1.)

        def project(q):
            frames = kin.transforms(dict(zip(w.p.ARM+w.p.GRIPPER,(*q,*grip),strict=True)))
            return (frames[w.c.held.TOOL_LINK]@relation)[:3]

        def sources():
            with lock:
                history = tuple(arm)
            poses, full = trace.snapshot()
            return history,poses,full,clock.sample()

        trace = IsolatedTrace(identity,fixture_ids,cylinder_ids)
        time.sleep(.3)
        # Same controller and pose callbacks, FK, guard and trace-writing
        # workload as a carry. The controller remains stationary throughout.
        manifest = guard.path.parents[1]/'sim-processes'/f'{guard.path.name}.tsv'
        pids = {name:int(pid) for name,pid,_ in
                (line.split() for line in manifest.read_text().splitlines())}
        pids.update(probe=os.getpid())
        if trace.child is not None:
            pids['pose_reader'] = trace.child.pid
        counters = cpu_ticks(pids)
        worker = CarryWorker(sources,project)
        with output.with_suffix('.load.jsonl').open('w',buffering=1) as stream, worker:
            started = time.monotonic()
            sim_started = clock.sample()[0]
            while time.monotonic()-started < duration:
                worker.check()
                guard.check()
                trace.check_sources(clock.sample()[0])
                state = feedback.snapshot()
                w.require(all(pilot.finite_slow(state.get(key)) for key in
                              ('joint_velocity','command_velocity','measured_velocity')),
                          'Arm became nonstationary during transport probe')
                w.available_memory()
                stream.write(json.dumps(dict(pose=w.xyz(start_poses[identity]),
                                             timestamp=time.monotonic(), controller=state))+'\n')
                time.sleep(.025)
        data['sustained_passed'] = True
        data['faults']=verify_faults(sources,project,trace)
    except BaseException as error:
        data['error']=str(error)
        raise
    finally:
        if started is not None:
            elapsed = time.monotonic()-started
            ending = cpu_ticks(pids)
            data.update(elapsed_s=elapsed,rtf=(clock.sample()[0]-sim_started)/elapsed,
                        cpu_percent_of_one_core={
                            k:100*(ending[k]-v)/(elapsed*os.sysconf('SC_CLK_TCK'))
                            for k,v in counters.items()})
        if worker is not None and worker.failure_context is not None:
            # Keep observing after the stationary deadline fails to capture recovery.
            time.sleep(.250)
        if worker is not None:
            data.update(statistics=statistics(list(worker.alignment.rows)),
                        comparisons=list(worker.alignment.rows),
                        failed_pair=worker.failure_context)
        if trace is not None:
            data['trace']=trace.evidence()
            trace.close()
        pilot.atomic(output,data)
        if feedback is not None:
            feedback.close()
        node.destroy_node()
        w.rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('layout',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--seconds',type=int,default=90)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 120:
        parser.error('--seconds must be between 1 and 120')
    benchmark(args.layout,args.output,args.seconds)
