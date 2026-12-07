# Audited stationary joint-axis retry

The saved pre-create attempt `20261207T203312Z-59648` raised
`RuntimeError: Gazebo runtime joint-axis readback unavailable` in
`runtime_profile.verify_gazebo`. The client returned false for
`/world/empty/state`, before joint-axis decoding or comparison.
No state response was captured, and the client evidence does not
establish whether a reply was emitted by the server. The request had
a configured 4000 ms timeout. The capture recorded no request start,
return, or measured elapsed time. The enclosing staging-attempt window
was monotonic 43639.083984148–43646.280579101 s, or 7.197 s.

The optional retry uses the same Transport node and read-only state
service. It makes a second serial request only when the first
Transport result is false with an empty payload. Both requests keep
the existing 4000 ms timeout. The active stationary guard and memory
watch are checked before each request and after successful validation.
A returned response must contain all five unique arm joint axes.
Joint-frame directions and the existing effort, velocity and position
limit comparisons must pass. A missing or mismatched axis, invalid
response, second transport failure or failed guard check ends the run.

The audit at `stage/joint-axis-readback.jsonl` records monotonic start
and end times, the result, byte count and response hash, retry decision,
and the validation outcome. It records verified joint values on
success and the first specific validation error on failure. The mode
ends after pre-create verification without creating cylinders or
planning. It retains the existing 100 ms guard and managed shutdown.

Use a fresh output directory and the exact reviewed latch list in the
local prepared workspace.

```bash
bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
  "$preview" "$reviewed" --dry-run --postupdate --initial-arm --three-color \
  --initial-fixtures --pre-create-only --retry-joint-axis-readback
```

The dry run and targeted offline tests passed. Live verification
requires separate authorization.
