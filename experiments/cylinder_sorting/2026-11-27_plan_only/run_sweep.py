"""Checkpointed cylinder pickup sweep against the private table."""

import argparse
from collections import Counter
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np

import cylinder_preview as c


def worker(item):
    global node, live, model, geometry, checked
    if checked % 12 == 0:
        verify_live(node, live)
    row = c.pickup_point(node, live, model, geometry, *item)
    checked += 1
    return row


def verify_live(node, live):
    c.memory_check()
    current = node.scene()
    c.held.read_gazebo_poses()
    if current.world != live.world or current.allowed_collision_matrix != live.allowed_collision_matrix:
        raise c.InfrastructureError('Shared MoveIt world changed during the plan-only sweep')
    a, b = (c.P.joint_values(scene.robot_state) for scene in (live, current))
    if max(abs(a[name] - b[name]) for name in c.P.ARM + c.P.GRIPPER) > .001:
        raise c.InfrastructureError('Live arm or gripper changed during the plan-only sweep')


def setup():
    global node, live, model, geometry, checked
    c.preview.rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = c.PlanNode()
    live = node.scene()
    verify_live(node, live)
    seed, jaw = c.P.load_pick_inputs()
    base = c.P.state_at(live.robot_state, c.reset.INITIAL, jaw(1.))
    model, kin = c.held.load_models(node.call, base)
    geometry = c.Geometry(kin, base, seed, jaw)
    checked = 1


def rows(archive):
    if not archive.exists():
        return {}
    records = (json.loads(line) for line in archive.read_text().splitlines())
    return {(row['radius_mm'], row['azimuth_deg']): row for row in records}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pilot', action='store_true')
    parser.add_argument('--workers', type=int, default=3)
    args = parser.parse_args()
    if args.pilot:
        setup()
        try:
            radius = 155
            representative = next(p for p in c.points() if p[:2] == (radius, 65))
            print(json.dumps(worker(representative), allow_nan=False), flush=True)
            verify_live(node, live)
        finally:
            node.destroy_node()
            c.preview.rclpy.shutdown()
        return
    record = c.HERE / 'pick_raw.jsonl'
    known = rows(record)
    pending = [item for item in c.points() if item[:2] not in known]
    if not pending:
        return
    tally = Counter('pass' if row['full_preview'] else row['failure_stage'] for row in known.values())
    setup()
    try:
        with record.open('a', buffering=1) as stream, mp.get_context('spawn').Pool(args.workers, initializer=setup) as pool:
            results = pool.imap_unordered(worker, pending)
            for i in range(len(pending)):
                while True:
                    c.memory_check()
                    try:
                        row = results.next(timeout=20.)
                    except mp.TimeoutError:
                        verify_live(node, live)
                    else:
                        break
                category = 'pass' if row['full_preview'] else row['failure_stage']
                tally[category] += 1
                stream.write(json.dumps(row, allow_nan=False) + '\n')
                if i % 10 == 0:
                    print('GRID', len(known)+i+1, dict(tally), flush=True)
        verify_live(node, live)
        print('COMPLETE', sum(tally.values()), dict(tally), flush=True)
    finally:
        node.destroy_node()
        c.preview.rclpy.shutdown()


if __name__ == '__main__':
    main()
