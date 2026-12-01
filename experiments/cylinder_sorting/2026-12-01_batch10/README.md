# Batch 10 recovery and closure stop

`dry_trajectories.json` records private replay of pre-close, transit, descent,
closure, both lifts, carry, release, 40 mm retreat, OMPL return and the
next-reset schema and collision check. No motion or pose request was sent.
`dry_settling.json` records mocked delayed-settle, 5 s timeout and
pre-execution rejection checks of the temporary wrapper. The dry checks
found timeout overshoot and missing endpoint data on an early validation
failure; both were fixed in `one_cycle.py` and the checks passed on rerun.
`recovery_dry.json` records separate private validation from the actual
pregrasp state, including gripper opening and the staged return.

`recovery.json` records the authorized opening, 40 mm rise and OMPL return.
The arm finished 0.000274 rad from saved start. The next cycle stopped at
closure, before its first lift, because the immediate six-joint endpoint
readback had joint 2 error −0.002096509 rad against the unchanged 0.002 rad
limit. The controller had reported success; peak closure tracking error was
0.034430 rad and the 23 mm switch occurred at 22.764 mm. The free-space
pregrasp settled in 0.611 s and its endpoint samples and errors are retained
in `cycle.json`.

The gripper remains closed at descent and the cylinder remains on the pick
table. No 20-trial batch or post-batch layout study ran. The memory CSVs
record available memory during dry planning, recovery and cycle.
