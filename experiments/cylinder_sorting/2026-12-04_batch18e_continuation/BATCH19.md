# Batch 19 proposed reliability evaluation

**Status** — Frozen sample manifest. Zero trials run. Start after review of the
qualification report and configuration.

Use the [frozen 1.0 rad/s Gazebo configuration](REPORT.md#frozen-configuration-for-batch-19)
with position gain 0.2 and fresh scene reset readback.

- **Population.** Cylinder center on the sorting table at 0.050 m Z, radius
  0.140–0.155 m and azimuth 50–120° from world +X toward +Y. Use the existing
  area-uniform annular-sector sampler, which draws squared radius uniformly,
  draws angle uniformly, and selects a colour for each position.
- **Seed and order.** Use Python's `random.Random(20261208)` through
  `scripts/sorting_sampler.py`. The seed was chosen for colour balance before
  any execution or planning at the new positions. The manifest gives seven
  red, seven green and six blue trials in fixed draw order. Regenerate the
  committed CSV with `python3 batch19_samples.py` from this directory. Keep
  every scheduled position, including any planning failures.
- **Session record.** Record the repository revision, ROS and Gazebo versions,
  DART engine, controller gain and rate, complete launch flags, runner
  options, and VM resources before the first trial. Preserve the sampled
  schedule even when planner decisions or simulator timing vary.
- **Trial boundary.** Use one fresh process and unique cylinder identity for
  each trial. Verify active controllers, fresh stationary feedback, saved
  start within 0.002 rad, gripper open, no attachments, and matching Gazebo
  and MoveIt scene readback. Spawn at the scheduled XYZ and confirm the actual
  seated pose before running the existing guarded cycle. Measure cycle wall
  time from pickup planning through verified reset and report preflight
  separately. Log the config, session, actual initial pose, stage outcomes,
  simulation clock, peak velocities and tracking, reaction wrench, grasp
  measurements, memory and stop reason.
- **Complete success.** A guarded, collision-checked pickup, stabilization,
  5 mm and additional 20 mm lifts within existing tolerances, retained carry,
  controlled release into the matching bin, settled containment, verified
  return within 0.002 rad of saved start, and reconciled reset. Apply the
  existing 0.020 rad arm tracking rule and actuator and memory guards. Report
  the under-180 s rate separately from completion reliability.
- **Denominators.** Record each attempted trial once as SUCCESS, FAILED
  (determinate task failure), or ABORTED (planning, infrastructure, guard,
  or incomplete protocol). Record physical sorting separately as SUCCESS,
  FAILED, or UNKNOWN. Report complete successes per attempted trial and per
  20 scheduled, physical success per determinate outcome, count of unattempted
  and unknown outcomes, Wilson 95% intervals and per-colour counts. Report the
  median, spread and range of complete cycle times.
- **Stopping.** A safety latch, ambiguous scene transaction, stale feedback
  or sustained memory problem stops the session and preserves evidence. Keep
  unrun rows as UNATTEMPTED. Any authorized fresh-session continuation starts
  at the next scheduled trial after boundary reconciliation. Preserve the
  initial outcome and all stop records.
