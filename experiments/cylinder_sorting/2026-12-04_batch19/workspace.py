"""Check twelve private pickup-and-carry plans without changing the live scene."""
import argparse
import math
import subprocess
import sys
import time

import evaluate as e

w = e.w
GRID = [(radius, angle, ('red', 'green', 'blue')[(i+j) % 3])
        for i, radius in enumerate((.140, .1475, .155))
        for j, angle in enumerate((50, 73, 97, 120))]
WORK = e.RUN / 'workspace'


def run_case(index):
    e.os.environ.update(e.OPTIONS)
    radius, angle, colour = GRID[index]
    x = radius * math.cos(math.radians(angle))
    y = radius * math.sin(math.radians(angle))
    prefix = WORK / f'point_{index+1:02}'
    output = prefix.with_suffix('.json')
    w.require(not output.exists(), 'Planning evidence already exists')
    row = {'id': f'grid-{index+1:02}', 'x_m': x, 'y_m': y, 'z_m': .050,
           'colour': colour, 'status': 'UNTESTED', 'candidate_count': None}
    watch = e.pilot.MemoryWatch(prefix.with_suffix('.memory.jsonl'),
                                lambda: 'workspace plan only', rss_ceiling_mib=512)
    watch.start()
    e.init_ros()
    node = w.PlanNode()
    node.memory_watch = watch
    started = time.monotonic()
    feedback = None
    try:
        guard = e.verify_runtime(node)
        feedback = e.pilot.FeedbackMonitor(lambda _: None, lambda: 'workspace plan-only boundary',
                                           prefix.with_suffix('.feedback.jsonl'))
        feedback.wait_initial()
        snapshot = feedback.snapshot()
        w.require(all(e.pilot.finite_slow(snapshot.get(key)) for key in
                      ('joint_velocity', 'command_velocity', 'measured_velocity')),
                  'Live scene is not stationary')
        feedback.close()
        feedback = None
        scene = node.scene()
        w.require(not scene.robot_state.attached_collision_objects and
                  all(w.controller_states(node).get(name)=='active' for name in w.CONTROLLERS),
                  'Live boundary has an attachment or inactive controller')
        actual_ids = [obj.id for obj in scene.world.collision_objects if obj.id.startswith('sorting_cylinder')]
        w.require(len(actual_ids) <= 1, 'Ambiguous live target identity')
        identity = actual_ids[0] if actual_ids else 'sorting_cylinder_workspace_preview'
        preview = w.drop.Preview(node, cylinder_id=identity, distance=False)
        fixture_ids = {spec.name for spec in w.objects(w.load()) if spec.floor_z_m is not None}
        fixtures = [obj for obj in scene.world.collision_objects if obj.id in fixture_ids]
        w.require({obj.id for obj in fixtures} == fixture_ids, 'Bin fixtures are incomplete')
        destination = next(spec for spec in w.objects(w.load()) if
                           spec.floor_z_m is not None and spec.color == colour)
        w.planning_diagnostics.install(w.c, prefix.with_suffix('.collisions.jsonl'), w.drop)
        try:
            _, _, selection = w.candidate_planner.choose(
                preview, x, y, fixtures, destination, w.c, w.p, max_candidates=6,
                wall_budget_s=55., evidence_dir=prefix.with_suffix('.candidates'),
                check=watch.check, prepared={})
            row.update(status='VALID_PICKUP_AND_CARRY', candidate_count=selection['examined'])
        except w.candidate_planner.PlanningExhausted as error:
            row.update(status='PLANNING_REJECTED', reason=str(error))
        guard.check()
        watch.check()
        preview.verify_live()
    except BaseException as error:
        row.update(status='UNTESTED', reason=str(error) or type(error).__name__)
        raise
    finally:
        if feedback:
            feedback.close()
        node.destroy_node()
        w.rclpy.shutdown()
        watch.close()
        row['wall_s'] = time.monotonic()-started
        if row['candidate_count'] is None:
            row['candidate_count'] = len(list(prefix.with_suffix('.candidates').glob('*.grasp.json')))
        e.pilot.atomic(output, row)
        print(row, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--point', type=int, choices=range(1, len(GRID)+1))
    args = parser.parse_args()
    WORK.mkdir(exist_ok=True)
    if args.point is not None:
        run_case(args.point-1)
        return
    for index in range(1, len(GRID)+1):
        subprocess.run([sys.executable, '-u', __file__, '--point', str(index)], check=True)


if __name__ == '__main__':
    main()
