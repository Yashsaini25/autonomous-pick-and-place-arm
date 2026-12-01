# Batch 7 polling stop

`set_pose_events.jsonl` records the seeded reset and attempted green +X
drop. The reset was unconfirmed after 5.011 s but matched the stable pick
pose at the first 0.5 s poll. Independent Gazebo and MoveIt readbacks are
in `reconcile.json`.

The drop request was unconfirmed after 5.006 s. Polling for 20 s never
found the requested 61 mm cylinder center height within 0.1 mm; the
cylinder had settled at 35.999 mm in the green bin. The rule required a
stop. No drop trajectory was accepted as a completed trial, no home or
cycle followed, and MoveIt still held the original pick pose. The helper
logs confirmed reply latency as well as unconfirmed reply and polling
delay. For a falling object, the transient target may have passed before
the unconfirmed reply returned; a settled readback alone does not prove
that the release target was attained within the required tolerance.

The earlier two unconfirmed green drop stops cannot be retrospectively
shown avoidable: neither recorded a target-height match within the new
polling window. The Batch 7 stable reset demonstrates a verified case of
the new rule.
