"""Read the live scene and evaluate the requested table in a private copy."""

import json
import math
import sys

import numpy as np
from moveit.core.collision_detection import CollisionRequest, CollisionResult

import cylinder_preview as c


def evaluate(node):
    live = node.scene()
    c.held.read_gazebo_poses()
    c.memory_check()
    _, jaw = c.P.load_pick_inputs()
    model, _ = c.held.load_models(node.call, live.robot_state)
    states = c.saved_states(live.robot_state, jaw)
    request = CollisionRequest()
    request.contacts = True
    request.max_contacts = 100

    def checks(scale, positive_control=False):
        fixture = c.table(scale)
        if positive_control:
            fixture.primitives[0].dimensions[2] = .6
            fixture.pose.position.z = .3
        private = c.scene_with(live, fixture)
        local = c.P.local_scene(private, model)
        counts, first = {}, {}
        for index, (stage, state) in enumerate(states):
            local.set_current_state(state)
            result = CollisionResult()
            local.check_collision(request, result)
            if result.collision:
                counts[stage] = counts.get(stage, 0) + 1
                first.setdefault(stage, dict(sample=index, contact_count=result.contact_count))
        return dict(counts=counts, first=first)

    baseline = checks(0.00001)
    if baseline['counts']:
        raise RuntimeError(f'Private scene collides even with a negligible table: {baseline}')
    control = checks(8., positive_control=True)
    if not control['counts']:
        raise RuntimeError('A private obstacle enclosing the robot did not register a collision')
    full = checks(1.)
    lo, hi = 0., 1.
    collision_limit = None
    if not full['counts']:
        lo = 1.
        for hi in (2., 4., 8., 16.):
            if checks(hi)['counts']:
                break
            lo = hi
    if hi > lo:
        for _ in range(13):
            mid = (lo + hi) / 2
            if checks(mid)['counts']:
                hi = mid
            else:
                lo = mid
        collision_limit = hi
    after = node.scene()
    stable = after.world == live.world and after.allowed_collision_matrix == live.allowed_collision_matrix
    if not stable:
        raise RuntimeError('Shared planning scene changed during preflight')
    center, dimensions = c.table_spec()
    return dict(
        world_ids=[obj.id for obj in live.world.collision_objects],
        table_center_m=center.tolist(), angle_deg=math.degrees(c.TABLE_ANGLE),
        full_dimensions_m=[*dimensions, c.TOP], full_table=full,
        largest_checked_scale=lo, first_colliding_scale=collision_limit,
        largest_checked_dimensions_m=[*(dimensions * lo), c.TOP],
        just_over_limit=checks(hi) if collision_limit else None,
        positive_control=control, checked_states=len(states),
        available_mib=c.memory_check()/1024, shared_world_stable=stable)


def main():
    c.preview.rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = c.PlanNode()
    try:
        result = evaluate(node)
        print(json.dumps(result, indent=2), flush=True)
        (c.HERE / 'table_preflight.json').write_text(json.dumps(result, indent=2) + '\n')
    finally:
        node.destroy_node()
        c.preview.rclpy.shutdown()


if __name__ == '__main__':
    main()
