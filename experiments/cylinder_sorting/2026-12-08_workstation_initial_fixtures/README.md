# Initial-world workstation fixtures

The stationary diagnostic builds the initial arm world with the baseboard,
arm mount, pickup table, and three trays from the three-color layout's
`make_sdf` generator. SDFormat requires unique names in the combined
world. The assembler gives the fifteen colliding tray visual names a
`_visual` suffix. The generated poses, geometry and collision names
match the ordinary staging models.

In the local prepared workspace, run the existing guarded startup
launcher with a fresh output directory and the exact reviewed IDs.

```bash
bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
  "$preview" "$reviewed" --dry-run --preupdate --initial-arm --three-color --initial-fixtures
```

The preview uses `gz sim -s -r --wait-for-assets`. The initial world
contains the arm, ground and six fixtures. Staging requires exactly that
boundary in Gazebo and a fresh MoveIt scene. It verifies the fixture
poses independently before creating any cylinders. Only the three
cylinders go through Gazebo's create service. Staging still reads back
all fixtures and cylinders, mirrors the full scene into MoveIt, and
checks the geometry, saved-start collision state and joint drift. Fresh
observer preflight and the stationary guard still gate private planning.
The local launcher and staging path require the previous on-host
readback and observer changes. Live staging requires separate approval.

## Independent planning gaps

Run `align_planning.py SAVED_RUN` on the three-color capture
`20261207T195843Z-55120`. It pairs the observer and arm gaps by simulation
stamp and clips Gazebo phase markers to the union of their monotonic
intervals. Candidate artifact times place the first gap during GREEN-1
and the second during RED-1. Both were after staging and preflight.

| Candidate | Arm DDS-source gap | Observer source gap | Completed iterations | Update in joined interval |
| --- | ---: | ---: | --- | ---: |
| GREEN-1 | 132.160 ms | 129.660 ms | 62261–62270 | 72.515 ms |
| RED-1 | 151.916 ms | 150.166 ms | 99061–99070 | 122.637 ms |

GREEN-1 included 24.313 ms after Update at iteration 62264 and a
24.228 ms Update at 62266 with 23.636 ms thread CPU. RED-1 included
35.364 ms Update at 99063 with 3.219 ms CPU and 71.463 ms Update at
99064 with 11.618 ms CPU. No PreUpdate packet intersects either interval.
The capture has phase-level Update wall and CPU timing and lacks
individual Update callback coverage. The guest heartbeat continued
through both intervals.

## Stationary initial-fixture result

Session `20261207T201438Z-57407` verified six preloaded fixture poses
before exactly three accepted cylinder create requests. The complete
Gazebo and MoveIt checks, live observer preflight at iteration 55450,
and all three private plans and return paths passed.

The worst staging physics gap fell from 282.015 to 169.778 ms. The
worst arm DDS-source gap fell from 366.615 to 208.529 ms. Staging
still exceeded 100 ms, with two physics gaps and three arm publication
gaps. The largest physics gap included a UserCommands callback with
164.853 ms wall time and 154.581 ms thread CPU during cylinder creation.
The largest arm gap ended before the first cylinder create.

Two BLUE-1 gaps also remained. Arm DDS-source gaps were 132.754 and
122.366 ms, and observer source gaps were 132.330 and 105.311 ms.
Iteration 115034 spent 28.399 ms in Update with 7.470 ms CPU and
44.274 ms after Update. In the second window, iterations 115675 and
115679 spent 24.136 and 27.403 ms in Update, with 20.687 and 19.778 ms
CPU respectively. There were no matching PreUpdate callback packets.

Managed shutdown verified the pause and all five registered process
stops. It preserved the original 58 latches and the new shutdown latch.
Raw logs, independent fixture staging verification, and the phase
comparison are in the local
`logs/workstation-initial-fixtures-live-20261207T201435Z/` directory.
