"""Replay a passive Gazebo capture in original wall-arrival order."""

import argparse
from collections import deque
import json
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree

import station
from carry_feedback import Arm, CarryFeedbackError, PhysicsAlignment, PhysicsSample
from analyze_state_sources import percentiles


def replay(rows, identity, duration):
    horizon = 0.
    events = []
    for row in rows:
        horizon = max(horizon,row['received_s'])
        if row['source'] in ('arm','clock',3):
            events.append(row)
    events.sort(key=lambda row:row['received_s'])
    if not events:
        raise ValueError('No synchronized observer or independent feedback in the capture')
    arms = deque(maxlen=128)
    poses = deque(maxlen=128)
    clock = None
    guard = PhysicsAlignment()
    kin = relation = None
    arm,gripper = station.w.p.ARM,station.w.p.GRIPPER
    numpy = station.w.p.np
    held = station.w.c.held

    def tool(joints, grip):
        values = dict(zip(arm+gripper,(*joints,*grip),strict=True))
        return kin.transforms(values)[held.TOOL_LINK]

    def project(joints, grip):
        return (tool(joints,grip)@relation)[:3]

    started = None
    last_arm_time = last_clock_time = -1.
    last_packet = None
    rejected = None
    index = 0
    now = events[0]['received_s']
    failed = None
    first_sequence = None
    while now<=horizon:
        while index<len(events) and events[index]['received_s']<=now:
            event = events[index]
            index += 1
            source = event['source']
            received = event['received_s']
            if source=='arm':
                stamp = event['sim_ns']*1e-9
                if started is not None and stamp<last_arm_time:
                    rejected = 'Independent arm simulation timestamp regressed'
                if stamp>last_arm_time and set(event['positions'])==set(station.w.p.ARM):
                    last_arm_time = stamp
                    arms.append(Arm(stamp,received,tuple(event['positions'][name] for name in station.w.p.ARM)))
            elif source=='clock':
                stamp = event['sim_ns']*1e-9
                if started is not None and stamp<last_clock_time:
                    rejected = 'Independent clock simulation timestamp regressed'
                if stamp>last_clock_time:
                    last_clock_time = stamp
                    clock = (stamp,received)
            elif identity in event['models']:
                if set(event['joints'])!=set(arm+gripper):
                    raise ValueError('Wrong joint set in synchronized physics capture')
                if started is not None and last_packet is not None and (
                        event['sequence'] != last_packet['sequence']+1
                        or event['iteration'] <= last_packet['iteration']
                        or event['sim_s'] <= last_packet['sim_s']):
                    rejected = 'Physics observation has a dropped or out-of-order sample'
                last_packet = event
                poses.append(PhysicsSample(event['sequence'],event['sim_s'],event['producer_s'],
                                           received,tuple(event['models'][identity][1:]),event['iteration'],
                                           tuple(event['joints'][name][1] for name in arm),
                                           tuple(event['joints'][name][1] for name in gripper)))
        if arms and poses and clock:
            if started is None and now-events[0]['received_s']>=1.:
                fixed = poses[-1]
                model_file = station.ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf'
                state = SimpleNamespace(joint_state=SimpleNamespace(
                    name=arm+gripper, position=(*fixed.joints,*fixed.gripper)))
                kin = held.Kinematics(ElementTree.parse(model_file).getroot(),state)
                relation = numpy.linalg.solve(tool(fixed.joints,fixed.gripper),(*fixed.xyz,1.))
                started = now
            if started is not None:
                try:
                    if rejected:
                        raise CarryFeedbackError(rejected)
                    guard.check(tuple(arms),tuple(poses),now,project,clock=clock)
                    if first_sequence is None:
                        first_sequence = guard.last.sequence
                except CarryFeedbackError as error:
                    failed = dict(error=str(error),check_monotonic_s=now,
                                  last_good=None if not guard.rows else guard.rows[-1],
                                  recent_pose=[vars(pose) for pose in list(poses)[-2:]],
                                  arm=vars(arms[-1]),clock=clock)
                    break
                if duration is not None and now-started>=duration:
                    break
        now += .005
    comparisons = list(guard.rows)
    count = 0 if first_sequence is None else guard.last.sequence-first_sequence+1
    return dict(elapsed_s=0. if started is None else now-started, comparisons=count,
                attachment_peak_mm=1000*guard.peak_m,
                capture_to_check_ms=percentiles(
                    1000*(r['checked_monotonic_s']-r['pose_producer_monotonic_s']) for r in comparisons),
                failure=failed,basis='URDF FK and a stationary reference observation')


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('trace',type=Path)
    cli.add_argument('cylinder')
    cli.add_argument('--seconds',type=float)
    cli.add_argument('--from-monotonic',type=float,default=0.)
    args = cli.parse_args()
    with args.trace.open() as data:
        result = replay((row for row in map(json.loads,data) if row['received_s']>=args.from_monotonic),
                        args.cylinder,args.seconds)
    print(json.dumps(result,indent=2))
