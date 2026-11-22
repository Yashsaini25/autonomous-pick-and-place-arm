# Gazebo yaw sweep

9/9 preview layouts. 5 Batch 1 rows and 5/10 Batch 2 rows logged.

## Phase 0 — saved cube center and hypothetical ready arm

| Cube yaw | Face and passing heading | Jaw-axis yaw |
|---:|---|---|
| -8° | +X +5° | -3.00° |
| -6° | +X +3° | -3.00° |
| -4° | +X +1.5° | -2.50° |
| -2° | +X +0° | -2.00° |
| +0° | +X -1.5°, +X -3° | -1.52°, -3.00° |
| +2° | +X -5° | -3.00° |
| +4° | None |  |
| +6° | None |  |
| +8° | +X -10° | -2.00° |

8 passing headings span -3.00° to -1.52°. Maximum departure from −2.5° is 0.98°.

## Live trials

| Trial | Cube yaw (°) | Max pad angle | Min edge distance | First rise (mm) | Total rise (mm) | Release clearance (mm) | Release yaw (°) | Outcome |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| 1.1 | -2.500 | 1.030° | 6.978 mm | — | — | — | — | closure check blocked lift |
| 1.2 | -2.500 | 1.030° | 6.977 mm | — | — | — | — | closure check blocked lift |
| 1.3 | -2.500 | 1.030° | 6.977 mm | — | — | — | — | closure check blocked lift |
| 2.1 | 0.000 | 2.513° | 2.127 mm | 0.014 | 0.014 | — | — | failed first lift |
| 2.2 | -2.000 | 1.030° | 6.980 mm | 5.002 | 24.995 | — | — | pass |
| B2.1 | -2.500 | 1.030° | 6.977 mm | 5.002 | 24.996 | 1.746 | -3.334 | pass |
| B2.2 | -2.500 | 1.030° | 6.977 mm | 5.002 | 24.997 | 1.748 | -3.337 | pass |
| B2.3 | -4.000 | 1.592° | 4.184 mm | 4.999 | 4.999 | — | — | batch stopped |
| B2.9 | — | — | — | — | — | — | — | no valid grasp |
| B2.10 | — | — | — | — | — | — | — | no valid grasp |

## Observed window and thresholds

3 successful trial(s) at measured yaws -2.00°, -2.50°, -2.50°. The extremes only bound the observed passing points. Unmeasured and rejected yaws can fall between them.
Among 3 passes and 1 completed failures, the largest passing pad misalignment was 1.03° and the smallest passing edge distance was 6.98 mm.
- Maximum pad angle. A provisional separator at 1.77° separates these observations only.
- Minimum edge distance. A provisional separator at 4.55 mm separates these observations only.

### Earlier data — different cube positions and prior grasp trials

| Earlier trial | Cube yaw | Heading | Max modeled pad angle | Min modeled edge distance | Measured 5 mm test |
|---|---:|---:|---:|---:|---|
| Reference pass | −4.00° | +1.50° | 1.59° | 7.78 mm | 4.999 mm rise |
| −7° heading failure | +4.95° | −7.00° | 7.97° | 0.21 mm | 0.035 mm rise |

Each earlier entry is one trial. The reference is a confirmed 5 mm hold and is separate from the full-lift count above.

## Batch status

Batch 1 stopped after a successful lift at −2° when the reset detected 1.710 mm clearance before release. Its three −2.5° trials used the original closure limit and stopped before lifting.
Batch 2 stopped at B2.3. target yaw -4°; measured start XYZ (m) [0.0697082, 0.1413402, 0.05]; batch stopped: Cube left support footprint or Gazebo reported an invalid cube pose

At the −4° stop, a separate Gazebo read measured 23.648 mm of clearance
with the cube held. The cube's projection reached 12.536 mm from the
support center along X, exceeding the 12.500 mm half width by 0.036 mm.
This confirms the footprint violation even though the gripper was still
holding the cube. The extra lift does not count as a completed trial.
Five scheduled motion trials and final yaw restoration are pending.
The +4° and +6° skips were recorded from Phase 0 without setting those yaws.
