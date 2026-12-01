# Gripper guard audit

| Move or check | Previous threshold | Updated threshold |
|---|---:|---:|
| Pre-close and closure before the 23 mm/movement switch | 0.02 / 0.06 rad | 0.06 rad |
| Closure after switch | 0.02 rad | 0.01 rad |
| Opening after failed grasp, release, reset or recovery | 0.02 rad | 0.06 rad |
| Closure settled endpoint per joint | 0.01 rad | 0.01 rad |
| Opening endpoint | 0.002 rad | 0.002 rad |
| Gripper stall: error >0.10 rad with joint within 0.002 rad of start | no explicit classification | stop and report |
| Arm tracking, including while gripper moves | 0.02 rad | 0.02 rad |

The controller goal carries a 0.06 rad gripper path tolerance. The wrapper
checks the stricter contact-phase 0.01 rad itself after the switch. Arm
limits and the gripper-opening endpoint limit are unchanged.
