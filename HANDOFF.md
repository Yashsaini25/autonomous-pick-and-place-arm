# Handoff

Batch 18E is closed. The qualified Gazebo profile uses a configured
1.0 rad/s arm ceiling, position gain 0.2, a 100 Hz controller and 1 ms
physics. Free-space commands use 0.30 rad/s and 0.60 rad/s². The
0.02 rad tracking limit, provisional 0.433 kg model, actuator ceilings
and gripper are retained. The 218.88-second profile and other rollback
profiles remain available.

Batch 19 is complete. All 20 original samples were attempted once.
There were 16 verified simulated physical sorts, 14 complete and
uninterrupted protocols, six aborts and four unknown physical outcomes.
Trials 1–9 retain their historical results. Trial 9 sorted, then
failed return timing validation before motion. The original paths and
private return scene were unavailable, so the diagnosis used a labelled
private reconstruction. The original preflight recorded 230a1bd and the
continuation used ffdd5e5. Both used the same frozen motion settings.

One operator-authorized restart preceded sample 10. Automatic recoveries
5 and 6 were used after planning aborts on samples 11 and 18. All six
authorized automatic recoveries have now been used, and no samples
remain to run. Session 20261204T183733Z-112753 was stopped after verified
return and empty attachment state. Preserve historical guard latches.

Use the [current Batch 19 report](experiments/cylinder_sorting/2026-12-05_batch19_continuation/REPORT.md)
and [review index](experiments/cylinder_sorting/2026-12-05_batch19_continuation/README.md)
for the presentation. The approved continuation commit 3919112 is on
origin/main. The upload ZIP is `batch19_review.zip` at the workspace
root. Demonstration visuals still need to be captured. Keep Gazebo
stopped until a demonstration is requested. Vision, speed optimization,
hardware calibration and single-servo gripper work remain deferred.

The separate presentation demo sorted green 14, red 16 and blue 13 in
one Gazebo world in 496.38 s. A pre-pickup monitoring stop was preserved,
then the unchanged scene and guard passed re-admission. No scene reset
or intervention occurred after sorting began. The five-object geometry
check found inadequate separation within the frozen release envelope.
See the [demo instructions and evidence](experiments/cylinder_sorting/2026-12-06_presentation_multi_object/README.md).
Gazebo was stopped after the final screenshots. The single-object demo,
rollback profiles and Batch 19 remain available.

Workstation baseline 992006f, lift fix 2853e1a and prior carry
evidence a846108 are on origin/main. Preserve the accepted geometry,
all earlier archives, bdcb02b and Batch 19.

The aligned carry monitor passed offline replay and 580 stationary
comparisons. It retains the 4 mm limit, 100 ms carry freshness and lift
timestamp checks, and 0.02 rad arm tracking limit. During the one
authorized run in 20261206T101231Z-14035, the green cylinder passed both
lifts and 147 synchronized carry comparisons. Peak attachment error
was 0.04362 mm. The active legacy stream lagged by up to 1817 ms.
The isolated path detected an unpaired observation older than 100 ms
and cancelled. No placement occurred. The five-object gates remain
closed. Gazebo is stopped. Preserve the latches and evidence.
See the [carry timing record](experiments/cylinder_sorting/2026-12-06_workstation/CARRY_ALIGNMENT.md).

The approved 3856fee is on origin/main. Two read-only guarded benches
passed three private plans. The native topic reader reproduced a
116.13 ms callback gap. The passive physics observer paired 1,140
observations before a shared pose, arm and clock gap made the last
bracket 103.88 ms old. Both stopped at the existing freshness limit.
Seventeen offline tests passed. No arm motion or five-object plan was
admitted. Gazebo is stopped and both shutdown latches are preserved.

The approved 7c4bc4e is on origin/main. The earlier rejected repeat
bench remains closed. Newly reviewed stationary diagnostics found
Gazebo progression gaps even with the robot alone and separate
native DDS delivery delays. The opt-in same-iteration observer reads
all 11 actual joints and cylinder/fixture poses. Twenty-six tests
and four narrow/integrated private plan sets passed. A deliberate
Gazebo pause latched the independent actuator guard.

Serial dispatch and UDPv4 were tested independently of robot settings.
The UDP capture reached 110.22 ms physics and 111.49 ms arm gaps.
No sorting run or five-object planning was admitted. All four new
Gazebo sessions are stopped and their latches are preserved.
Work remaining is to identify the server wait owner or eliminate
the step stalls. Kernel scheduler tracing is restricted in this
environment. [Diagnostic record and raw evidence](experiments/cylinder_sorting/2026-12-06_workstation/SYNCHRONIZED_STATE.md)

The approved 2d7afbe is on origin/main. Five stationary progression
configurations and the separate caller trace are complete. The
robot-only step reached 681.78 ms with a simultaneous 620 ms sampler
gap. Two 102 ms integrated waits were located at Gazebo's PostUpdate
completion barrier. The delayed worker remains unidentified.
UDPv4 and the observer remain selectable. Thirty-five offline tests
passed, with all current calibration and safety limits preserved.

Gazebo is stopped. The 100 ms gate kept sorting and five-object
planning closed. Preserve boundary_checks.jsonl and all rollbacks.
The [progression report](experiments/cylinder_sorting/2026-12-06_workstation/PROGRESSION.md)
includes the raw traces, clock audit, and native Ubuntu/UTM procedure.

The operator approved `579b8eb`. Its committed file list was
verified and the commit is on `origin/main`. Gazebo is stopped and
`logs/sim-processes` has no active manifests. The last managed session
was `20261206T125431Z-32972`. Its orderly shutdown and retained latch
are recorded in `logs/stop-sim-20261206T125815Z-33997.log` and
`logs/actuator-guard/20261206T125431Z-32972`. Preserve all 32
pending historical guard records, the diagnostic archives, the
qualified rollbacks and `boundary_checks.jsonl`. The 100 ms sorting
gate remains closed. Await explicit approval after the reboot before
starting Gazebo.

## After the VM memory change

The operator will power down Ubuntu and change the UTM allocation from
6 GB to 5 GB. Keep QEMU, ARM64, four vCPUs and the 4 GiB guest swap
configuration. The host is an 8 GB Apple M1 MacBook Air. The
operator's pre-change macOS snapshot showed yellow memory pressure,
3.20 GB compressed memory and 1.85 GB swap usage. A short
`vm_stat` capture showed compression, decompression and occasional
swap-ins with zero new swap-outs. The operator's Ubuntu snapshot
showed about 2.9 GiB available and 149 MiB swap usage. These snapshots
were separate from the 120-second timing captures. The guest check
before this handoff reported 5,515,944 KiB total, 2,834,916 KiB
available, 4,194,300 KiB swap total and 154,624 KiB swap used.

With Gazebo stopped after reboot, record UTC time, guest
`MemTotal`, `MemAvailable`, `SwapTotal`, `SwapFree`, CPU count and
guest memory pressure. On the Mac, record Activity Monitor memory
pressure and compressed memory. Take timestamped `vm_stat` and
`sysctl vm.swapusage` snapshots before and after each timed window,
with comparable host workload and power conditions. Compare the
paging counter deltas as well as occupancy. The Mac baseline above
supplies context, and the prior raw host snapshot was outside the
timed run.

The 6 GB comparison target is the integrated default-DDS capture at
`logs/workstation-progression/integrated-update/summary.json`, also
in the committed progression evidence archive. Its 120-second run
had three steps over 100 ms, a 101.99 ms maximum single-step gap,
a 117.29 ms ten-step gap, a 116.31 ms arm callback gap, a 102.05 ms
ROS clock gap and RTF 0.946. The controller DDS p99/max were
1.67/4.75 ms. The separate Gazebo-free 120-second heartbeat max was
9.32 ms. Compare these metrics, guest swap-in/out, memory pressure and
the Gazebo main-thread wait at 5 GB. Record the workload, guard outcome
and any missed deadline. A quieter window alone leaves sorting
admission closed.

### Reproduce the matched window

Use the same Bash session for these blocks. Prepare the existing Release
tools and a fresh output directory. The previous `/tmp` paths are boot-local.

```bash
cd /home/yash/autonomous_pick_place_ws
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1
unset FASTDDS_BUILTIN_TRANSPORTS WORKSTATION_CARRY_MONITOR WORKSTATION_OBSERVER_SOCKET
trial="logs/workstation-memory-5gb-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$trial"
station=experiments/cylinder_sorting/2026-12-06_workstation
build=logs/workstation-progression-build
cmake -S "$station/pose_reader" -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" -j2
scope=$(mktemp -d /tmp/workstation-phase-XXXXXX)
stock=/opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/worlds/empty.sdf
python3 "$station/prepare_feedback_world.py" "$stock" "$scope/phase.sdf" \
  --progression "$build/libworkstation_progression.so" "$scope/phase.sock"
"$build/workstation_guest_clock" "$trial/guest-idle.txt" 120
```

After explicit startup approval, review the historical IDs from the
last stopped session's `prior-stopped-guards.txt` plus that session
itself. The list currently covers every pending latch. Use those
exact reviewed IDs and retain their files. Start the stationary
comparison with the same default DDS, parallel post-update and
phase-only instrumentation as the 6 GB integrated run.

```bash
last=20261206T125431Z-32972
reviewed=()
while IFS= read -r id; do
  reviewed+=(--prior-stopped-guard "$id")
done < "logs/actuator-guard/$last/prior-stopped-guards.txt"
reviewed+=(--prior-stopped-guard "$last")
if scripts/start_sim.sh --headless --no-scene --robot-model realistic \
  --actuator-profile provisional --controller-profile gain-0.2 \
  --performance-profile velocity-1 --observer-world "$scope/phase.sdf" \
  "${reviewed[@]}"; then
  python3 "$station/station.py" "$trial/private" &
  planner=$!
fi
```

Set `manifest` to the single active `.tsv` from
`logs/sim-processes` for the new managed session. Start the 120-second
recording when `$trial/private/status.json` first reports
`PLAN_ONLY` so the window includes the remaining private planning.
Preserve any stopped or missed window as evidence.

```bash
bash "$station/record_progression.sh" "$manifest" "$scope/phase.sock" \
  "$build" "$trial/integrated" 120
wait "$planner"
scripts/stop_sim.sh
output="$trial/integrated"
python3 "$station/analyze_progression.py" "$output/phases.bin" \
  --scheduler "$output/scheduler.jsonl" --native-ros "$output/ros.txt" \
  --guest-clock "$output/guest-clock.txt" > "$output/summary.json"
```

This is a stationary diagnostic with private planning. The existing
100 ms freshness, 4 mm lift and attachment, 0.02 rad tracking, and
actuator and memory protections apply in their existing scopes.
