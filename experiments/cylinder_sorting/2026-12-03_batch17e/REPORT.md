# Batch 17E: five-trial integrated sorting pilot

The user authorized this separate pilot after bounded model-reuse and containment validation, explicitly preserving the Batch 16 and Batch 17D historical stops. Five seeded, previously planning-validated positions were used in order; all physical sorting outcomes were successful, and four of five full protocols completed. The five-consecutive-complete-success target was not met. No failed or aborted trial was repeated or replaced.

| Pilot trial | Original sample | Colour | Pickup XY m | Physical sorting | Complete protocol | Hold s | Release error mm | Cycle wall s |
|---:|---:|---|---|---|---|---:|---:|---:|
| 1 | 8 | blue | -0.06419, 0.13765 | SUCCESS | ABORTED: next spawn unconfirmed | 76.62 | 0.0078 | 277.42 |
| 2 | 14 | green | 0.03804, 0.13541 | SUCCESS | SUCCESS | 108.86 | 0.0198 | 310.61 |
| 3 | 16 | red | 0.01248, 0.15327 | SUCCESS | SUCCESS | 113.69 | 0.0080 | 309.73 |
| 4 | 13 | blue | -0.03881, 0.14407 | SUCCESS | SUCCESS | 81.38 | 0.0077 | 287.64 |
| 5 | 19 | red | 0.05087, 0.13508 | SUCCESS | SUCCESS | 121.00 | 0.0048 | 307.45 |

Physical success is confirmed settled containment in the matching bin. Complete success additionally requires checked return and scene reconciliation. Mean cycle wall time was 298.57 s, including planning, execution and reset. Exact phase and tracking records are in each trial's JSON and the archived traces; a complete non-overlapping execution-time breakdown was not captured. Total pickup-and-release planning per trial was 55.77, 79.68, 71.02, 88.18 and 70.55 s; measured carry planning was 8.94, 29.19, 28.87, 9.96 and 18.55 s. Final successful reset durations for trials 2–5 were 15.79, 16.80, 2.21 and 5.16 s. Trial 1 reset did not complete.

## Scene communication and recovery

Trial 1's cylinder was physically sorted and the arm returned home, but the next cylinder's create request returned unconfirmed after 5.003 s. Three scene-info requests timed out during the same reconciliation; later independent presence, pose and MoveIt reads succeeded, but the create request's terminal response remained unknown. Trial 1 remained ABORTED and its identity was retained as unresolved. The previously approved stationary simulator restart fallback was used: one recovery was durably reserved, the old Gazebo service process was verified terminated, a fresh sample-14 identity and fixtures were restored using the existing scene restorer, and a checked OMPL return reached saved start. The first registered stop attempt reported a MoveIt process-group timeout; the process then exited and a second registered stop check verified it gone before restart. No old request could target the new simulator process. One of two automatic recoveries was used.

Under integrated workload, the trial traces contain nine scene-info timeouts: 3 in trial 1, 3 in trial 2, 2 in trial 3 and 1 in trial 5. One additional scene-info timeout occurred during trial-4 preflight before that trial was marked in progress or any motion was sent. The pilot's direct preflight readback was corrected to use the existing bounded independent-readback retry, tested with synthetic unavailable responses, and the same still-unattempted trial was then started after a fresh boundary check. Trial 3 also had an unconfirmed remove reply after 5.008 s; independent readback established the old unique ID absent, the ID was permanently retired, and reconciliation proceeded under the existing isolation rule. The other create/remove replies were confirmed. These results demonstrate that the 30-iteration low-load lifecycle test did not eliminate integrated-workload communication failures; they do not establish the transport root cause.

## Memory and final state

A fresh runner process was used for each trial. Peak runner RSS for trials 1–5 was 225.16, 221.34, 224.10, 219.04 and 223.80 MiB respectively; minimum sampled available system memory during the trial sessions was 2,499 MiB. No system-memory, 512 MiB runner ceiling, rapid-growth or sustained-growth stop occurred during the pilot. Each completed runner exited without detected child processes, and independent boundary processes reconnected. Process recycling is containment, not a proven fix for the earlier model-construction-associated growth.

The final independent status readback showed active arm, gripper and joint-state controllers, no attached objects or cylinder, synchronized fixed fixtures, an open gripper and maximum saved-start error 0.000272 rad. The pilot ledger and records are independent of Batch 16; its historical records and stopped state were hash-checked unchanged. The new source model cache does not modify URDF, joint limits, masses, inertias, physics, controllers, grasp targets or collision permissions. The user-provided separate simulation-fidelity plan remains the next proposed phase; no calibration experiment was started.

`pilot_evidence.tar.gz` contains full synchronized traces, candidate scenes and trajectories, memory records, runner logs and restart-return evidence. Extract it into this report directory for replay. Per-trial summaries, progress and identity ledger remain separately readable.
