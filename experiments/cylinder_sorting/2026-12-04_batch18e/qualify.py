"""Prepare one historical pilot position or run one guarded qualification there."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

import rclpy
from gz.transport import Node

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / '2026-12-03_batch17e'), str(HERE.parent / '2026-12-01_batch16')]
from robot_arm_control.actuator_profile import VELOCITIES

import one_cycle as w
import pilot
import restart_recovery
from freshness import FeedbackMonitor
from identities import IdentityLedger
from instance_backend import Backend
from memory_watch import MemoryWatch


def prepare(directory, watch, sample=14):
    pick = pilot.samples()[pilot.SEQUENCE.index(sample)]
    ledger = IdentityLedger(directory / 'identities.json')
    identity = ledger.reserve(sample)
    ledger.update(identity, state='spawn_pending')
    restart_recovery.HERE = directory
    restart_recovery.restore_and_return(identity, watch, pick)
    ledger.update(identity, state='active', unresolved_spawn=False)
    pilot.atomic(directory / 'preparation.json', {'sample': sample, 'identity': identity})


def qualify(directory, watch, lifts, profile='reference'):
    os.environ['SORTING_LIFT_TIMING'] = lifts
    os.environ['SORTING_PREPARED_CARRY'] = '1'
    preparation = json.loads((directory / 'preparation.json').read_text())
    identity, sample = preparation['identity'], preparation['sample']
    pick = pilot.samples()[pilot.SEQUENCE.index(sample)]
    entry = IdentityLedger(directory / 'identities.json')._load()['instances'][identity]
    w.require(entry['state'] == 'active' and not entry.get('unresolved_spawn'), 'Cylinder operation unresolved')
    output = directory / 'qualification.json'
    with output.open('x') as stream:
        stream.write('{}\n')

    def event(record):
        with (directory / 'events.jsonl').open('a') as stream:
            stream.write(json.dumps({'wall_unix_s': time.time(), **record}, allow_nan=False) + '\n')

    pilot.log = event
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node = w.PlanNode()
    node.memory_watch = watch
    feedback = cycle = None
    reason = None
    started = time.monotonic()
    try:
        w.require(w.read_profile(node) == 'provisional_actuators' and node.performance_profile == profile,
                  'Active profile differs from the requested guarded qualification profile')
        guard = w.attach_active(w.ROOT, 'provisional_actuators')
        node.actuator_guard = guard
        node.actuator_guard_required = True
        feedback = FeedbackMonitor(lambda _:None, lambda:'18E preflight', directory / 'preflight.feedback.jsonl')
        backend = Backend(node, Node())
        pilot.preflight(node, backend, feedback, identity, allow_cancel_check=True)
        pilot.verify_spec(backend, pilot.mk_spec(pick, identity))
        feedback.close()
        feedback = None
        cycle = pilot.PilotCycle(node, Node(), output, w.load(), sample - 1, cylinder_id=identity)
        cycle.pilot_next_sample = None
        cycle.pilot_next_pick = None
        watch.phase = lambda: cycle.phase
        cycle.record.update(sample_index=sample, cylinder_identity=identity, guard_session=guard.path.name)
        cycle.run()
        w.require(cycle.record.get('complete'), 'Qualification did not complete')
    except BaseException as error:
        reason = str(error)
        raise
    finally:
        if cycle is not None:
            cycle.record['stop_reason'] = reason
            cycle.record['qualification_wall_s'] = time.monotonic()-started
            cycle.save()
            cycle.close()
        pilot.atomic(directory / 'result.json',
                     {'complete': bool(cycle and cycle.record.get('complete')), 'reason': reason})
        if feedback is not None:
            feedback.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('prepare', 'sort'))
    parser.add_argument('directory', type=Path)
    parser.add_argument('--lifts', default='half', choices=w.LIFT_DURATIONS)
    parser.add_argument('--sample', type=int, default=14, choices=pilot.SEQUENCE)
    parser.add_argument('--profile', default='reference', choices=VELOCITIES)
    args = parser.parse_args()
    if args.action == 'prepare':
        args.directory.mkdir(parents=True)
    watch = MemoryWatch(args.directory / (args.action + '.memory.jsonl'), lambda: args.action, rss_ceiling_mib=512)
    watch.start()
    try:
        if args.action == 'prepare':
            prepare(args.directory, watch, args.sample)
        else:
            qualify(args.directory, watch, args.lifts, args.profile)
    finally:
        watch.close()
