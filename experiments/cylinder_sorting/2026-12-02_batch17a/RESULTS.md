# Batch 17A experiment results

New private reconstructions; not historical trajectories. Candidate success counts denote task_pick passing transit, descent, closure and both lifts, not carry unless separately recorded. Joint-range experiments use a private collision robot model with altered joint limits; plan-only MoveGroup remains configured with original production limits. No physical limits are established.

| Sample | Pickup X,Y m | Original outcome | Runtime preview | Baseline pass/tested | Cap 44.96° pass/tested | B/C/D private pass/tested | Recorded-state contact pairs | Baseline carry |
|---:|---|---|---|---:|---:|---|---|---|
| 8 | -0.06419, 0.13765 | SUCCESS | PASS | 1/5 | 2/6 | 2/8 / 1/8 / 2/10 | base_link / link_5, link_1 / link_5, base_link / link_4 | pass |
| 10 | 0.09072, 0.11446 | ABORTED | REJECTED | 0/7 | 0/8 | 0/9 / 0/9 / 0/10 | base_link / link_5, link_1 / link_5, base_link / link_4 | not established |
| 12 | 0.05033, 0.14126 | ABORTED | PASS | 1/7 | 1/7 | 1/9 / 1/9 / 1/10 | base_link / link_5, link_1 / link_5, base_link / link_4 | pass |
| 13 | -0.03881, 0.14407 | SUCCESS | PASS | 1/7 | 1/7 | 1/9 / 1/9 / 1/10 | base_link / link_5, link_1 / link_5, base_link / link_4 | pass |
| 14 | 0.03804, 0.13541 | ABORTED | PASS | 1/8 | 1/8 | 1/10 / 1/10 / 1/10 | base_link / link_5, link_1 / link_5, base_link / gear_2 | pass |
| 16 | 0.01248, 0.15327 | SUCCESS | PASS | 1/5 | 2/6 | 2/8 / 1/8 / 2/10 | base_link / link_5, base_link / link_4, link_1 / link_5 | pass |
| 17 | 0.04312, 0.14521 | ABORTED | PASS | 1/5 | 2/6 | 2/8 / 1/8 / 2/10 | base_link / link_5, link_1 / link_5, base_link / link_4 | pass |
| 18 | -0.03046, 0.14857 | ABORTED | PASS | 1/5 | 2/6 | 2/8 / 1/8 / 2/10 | base_link / link_5, link_1 / link_5, base_link / link_4 | pass |
| 19 | 0.05087, 0.13508 | ABORTED | PASS | 1/7 | 1/8 | 1/10 / 1/9 / 1/10 | base_link / link_5, link_1 / link_5, base_link / link_4 | pass |

B: J2 −30° to +60°, J4 ±45°; C: J2 baseline and pickup cap 41.96°, J4 ±60°; D: J2 −30° to +60° and J4 ±60°. These ranges are hypothetical, not mechanically verified. The original joint bounds still apply to the shared MoveGroup transit service, limiting interpretation of candidates outside the original range.

Pairs above are from reconstructed recorded states in the current scene and captured ACM, which may differ from the original closure ACM. Detailed new descent invalid interpolation indices, states, and C++ contacts for samples 8 and 10 are in trajectory_comparisons.jsonl and trajectory_contacts.jsonl. Same saved sample 8 approach trajectories passed with and without bins; no sample 10 approach was produced for its failed descent candidates.

The saved-start valid and synthetic obstacle invalid controls and Python/C++ agreement are recorded in overlay_controls.json and validator_comparison.json. Active MoveIt URDF/SRDF matched the workspace source canonically and the active MoveIt package search order includes this workspace first. Padding values were zero and scales one in the captured planning scene. Historical private snapshots remain unavailable.

## First passing baseline candidate

| Sample | Yaw deg | IK joints rad | Recorded minimum transit/descent clearance mm | Matching-bin carry |
|---:|---:|---|---:|---|
| 8 | 50.00 | -0.6320, 0.6685, 0.8702, 0.3612, 0.6473 | 7.450573071853206e-08 | pass |
| 10 | — | no passing candidate | — | not established |
| 12 | 7.89 | 0.1886, 0.7241, 0.8146, 0.2756, 0.6937 | 7.450572468144782e-08 | pass |
| 13 | 42.58 | -0.4115, 0.7157, 0.8230, 0.2703, 0.6866 | 7.450572023893691e-08 | pass |
| 14 | 11.81 | 0.1895, 0.6293, 0.9094, 0.2063, 0.6152 | 7.450572725986593e-08 | pass |
| 16 | 20.34 | -0.1272, 0.6886, 0.8501, 0.3741, 0.6640 | 7.450573393555696e-08 | pass |
| 17 | 8.46 | 0.0957, 0.6643, 0.8744, 0.3585, 0.6439 | 7.450572769943985e-08 | pass |
| 18 | 36.59 | -0.3964, 0.6662, 0.8726, 0.3597, 0.6454 | 7.450572089594943e-08 | pass |
| 19 | 6.87 | 0.2474, 0.6645, 0.8742, 0.2347, 0.6441 | 7.450572226862916e-08 | pass |
