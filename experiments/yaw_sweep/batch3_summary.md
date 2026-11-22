# Gazebo yaw sweep

9/9 preview layouts. 5 Batch 1 rows, 5 Batch 2 rows and 6 Batch 3 rows logged.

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
| B3.1 | -4.000 | 1.592° | 4.184 mm | 4.999 | 24.990 | 1.754 | -3.404 | pass |
| B3.2 | -6.000 | 3.094° | 1.686 mm | 0.000 | 0.000 | -0.000 | -4.461 | failed lift |
| B3.3 | 0.000 | 3.995° | 1.369 mm | 0.031 | 0.031 | -0.000 | -1.012 | failed lift |
| B3.4 | — | — | — | — | — | — | — | not run: predicted outside the window |
| B3.5 | — | — | — | — | — | — | — | not run: predicted outside the window |
| B3.6 | — | — | — | — | — | — | — | not run: predicted outside the window |

## Observed window and thresholds

4 successful trial(s) at measured yaws -2.00°, -2.50°, -2.50°, -4.00°. The extremes only bound the observed passing points. Unmeasured and rejected yaws can fall between them.
Among 4 passes and 3 completed failures, the largest passing pad misalignment was 1.59° and the smallest passing edge distance was 4.18 mm.
- Maximum pad angle. A provisional separator at 2.05° separates these observations only.
- Minimum edge distance. A provisional separator at 3.16 mm separates these observations only.

### Earlier data — different cube positions and prior grasp trials

| Earlier trial | Cube yaw | Heading | Max modeled pad angle | Min modeled edge distance | Measured 5 mm test |
|---|---:|---:|---:|---:|---|
| Reference pass | −4.00° | +1.50° | 1.59° | 7.78 mm | 4.999 mm rise |
| −7° heading failure | +4.95° | −7.00° | 7.97° | 0.21 mm | 0.035 mm rise |

Each earlier entry is one trial. The reference is a confirmed 5 mm hold and is separate from the full-lift count above.

## Batch status

Batch 1 stopped after a successful lift at −2° when the reset detected 1.710 mm clearance before release. Its three −2.5° trials used the original closure limit and stopped before lifting.
Batch 2 stopped at B2.3. target yaw -4°; measured start XYZ (m) [0.0697082, 0.1413402, 0.05]; batch stopped: Cube left support footprint or Gazebo reported an invalid cube pose; held at 23.648 mm clearance, tool-cube distance 0.111 mm, stopped only by the 0.036 mm footprint overhang

## Batch 3 status

- B3.1: pass. target yaw -4°; measured start XYZ (m) [0.0697456, 0.1413979, 0.05]
- B3.2: failed lift. target yaw -6°; measured start XYZ (m) [0.0697722, 0.1414529, 0.05]; less than 4 mm of rise after initial lift
- B3.3: failed lift. target yaw +0°; requested heading -3°; measured start XYZ (m) [0.0697571, 0.1416524, 0.05]; less than 4 mm of rise after initial lift
- B3.4: not run: predicted outside the window. target yaw -8°
- B3.5: not run: predicted outside the window. target yaw +2°; requested heading -5°
- B3.6: not run: predicted outside the window. target yaw +8°

The seated cube was restored to -2.50° at ready.

The B2.3 row retains its original outcome and adds the measured held-cube endpoint. The Batch 3 footprint check applies only at seated checkpoints, with 2 mm tolerance.

## Gripper coupling

Joint 3 has no URDF mimic. The position controller commands it independently. The four-bar model solves each side from the same closure scalar using separate pivot coordinates. At the initial hold, the reference for joint 3 was −0.816572458 rad and its feedback was −0.816572481 rad. Joint 1 was commanded to −0.834480 rad. The 0.017908 rad difference is in the commanded geometry, while joint 3 followed its own target to within 2.3 × 10⁻⁸ rad.
