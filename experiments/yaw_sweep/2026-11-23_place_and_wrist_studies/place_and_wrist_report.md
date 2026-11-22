# Place trials and wrist studies

## A. Azimuth fit

World jaw headings use the midpoint of each available open-approach band. The destination is a single site and is identified separately below. Sites without a clear band have no response for the fit.

Available-site least squares fit (4 sites): jaw yaw = 0.967 × azimuth -62.70°. With slope fixed at one, the fitted offset is -64.60°.

| Site | Azimuth | Jaw data | Jaw used | Difference from azimuth − 65° |
|---|---:|---|---:|---:|
| R1A1 | 56.00° | no clear band | — | — |
| R1A2 | 67.00° | no clear band | — | — |
| R1A3 | 78.00° | no clear band | — | — |
| R2A1 | 56.00° | -10.00° to -8.01° | -9.00° | -0.00° |
| R2A2 | 67.00° | 1.00° to 2.99° | +2.00° | -0.00° |
| R2A3 | 78.00° | 12.00° to 13.99° | +13.00° | -0.00° |
| R3A1 | 56.00° | no clear band | — | — |
| R3A2 | 67.00° | no clear band | — | — |
| R3A3 | 78.00° | no clear band | — | — |
| destination | 27.41° | actual release mean of 5 trial(s) | -36.00° | +1.59° |

Ring test uses the 155 mm radius, azimuths 40°–90° at 5° spacing, and integer cube yaw samples near the predicted band. Yaws are folded into [−45°, 45°). Pass requires pad angles ≤1.6°, each edge distance ≥4 mm, and a complete model preview. The yaw search is local to the fitted band.

| Azimuth | Cube yaw samples completed | Passing cube yaws mod 90° |
|---:|---:|---|
| 40° | 9/9 | -27°, -26°, -25°, -24° |
| 45° | 9/9 | -22°, -21°, -20°, -19° |
| 50° | 9/9 | -17°, -16°, -15°, -14° |
| 55° | 9/9 | -12°, -11°, -10°, -9° |
| 60° | 9/9 | -7°, -6°, -5°, -4° |
| 65° | 9/9 | -2°, -1°, +0°, +1° |
| 70° | 9/9 | +3°, +4°, +5°, +6° |
| 75° | 9/9 | +8°, +9°, +10°, +11° |
| 80° | 9/9 | +13°, +14°, +15°, +16° |
| 85° | 9/9 | +18°, +19°, +20°, +21° |
| 90° | 9/9 | +23°, +24°, +25°, +26° |

## B. Private wrist roll

The private URDF inserts an approach-axis revolute joint between link_5 and the gripper assembly, with ±90° limits and zero motion at the original geometry. The prototype checks collision geometry, not actuator packaging, strength, cable routing, or grasp force. The private search uses several seeds, sampled approach, closure and lifts, and a bounded local joint-space transit. Its transit search differs from the production MoveIt transit. A failed search is not proof of unreachability.

| Site | Wrist rows evaluated | Production full passes on 5° grid | Private wrist full passes |
|---|---:|---|---|
| saved | 19/19 | — | -45°, -40°, -35°, -30°, -25°, -20°, -15°, +0°, +5°, +10°, +35°, +40°, +45° |
| R1A1 | 19/19 | — | -45°, -40°, +30°, +40°, +45° |
| R1A2 | 19/19 | — | -40°, -35°, -30°, -25° |
| R1A3 | 19/19 | — | -20°, -15° |
| R2A1 | 19/19 | -10° | -40°, -35°, -30°, -25°, -20°, -15°, -10°, -5°, +0°, +5°, +10°, +15°, +20°, +25°, +30°, +35°, +40°, +45° |
| R2A2 | 19/19 | +0° | -30°, -25°, -20°, -15°, -10°, +5°, +10°, +40°, +45° |
| R2A3 | 19/19 | — | -20°, -15°, -10°, -5°, +0°, +15°, +20°, +25° |
| R3A1 | 19/19 | — | -25°, -20°, -15°, -10°, -5°, +0°, +5°, +10°, +15°, +20°, +25°, +30°, +35°, +40°, +45° |
| R3A2 | 19/19 | — | -15°, -10°, -5°, +0°, +5°, +10°, +15°, +20°, +25°, +30°, +35°, +40°, +45° |
| R3A3 | 19/19 | — | -45°, -5°, +0°, +5°, +10°, +15°, +20°, +25°, +30°, +35°, +40°, +45° |

Private counts: {'pass': 99, 'clear open contact; no verified approach': 24, 'contact geometry only': 66, 'aligned IK only': 1}.
The resumed grid checks at most two full-path finalists per yaw and uses nearby passing solutions as seeds. Verified geometry passes from the first worker are retained. Its scenes could include the additional destination obstacle. The two resumed workers omit the destination to match the original workspace fixtures.

## Gazebo placement outcomes

Relative yaw is cube yaw minus jaw yaw folded into [−45°, 45°). Placement XY error is measured from the destination center; footprint margin is the minimum settled margin on the 60 mm support.

| Trial | Pickup yaw (°) | First rise (mm) | Total rise (mm) | Pick relative yaw (°) | Release relative yaw (°) | XY error (mm) | Footprint margin (mm) | Outcome |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| 1 | -4.0 | 4.999 | 24.990 | -1.500 | -0.980 | 0.181 | 15.863 | pass |
| 2 | -3.0 | 5.002 | 24.996 | 0.000 | -0.897 | 0.332 | 15.698 | pass |
| 3 | -2.5 | 5.002 | 24.997 | 0.000 | -0.897 | 0.206 | 15.799 | pass |
| 4 | -2.0 | 5.002 | 24.996 | 0.000 | -0.898 | 0.101 | 15.904 | pass |
| 5 | -3.0 | 5.002 | 24.996 | 0.000 | -0.906 | 0.202 | 15.807 | batch stopped |

- Trial 5: Gazebo set_pose reply did not confirm success; independent pose read verified the approved +1 mm setup before using it.; No valid transit, MoveIt 99999

4/5 logged trials passed. Mean XY error 0.205 mm, maximum 0.332 mm.
