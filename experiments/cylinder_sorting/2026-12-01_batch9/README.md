# Batch 9 pregrasp trace

`pregrasp_trace.csv` contains 101 read-only samples over 10 seconds. The
arm and current controller reference were constant to numerical precision.
The Batch 8 cycle record did not retain the actual pregrasp goal endpoint,
and the current controller reference may be a hold reference. Therefore
this trace cannot establish the error or settling time relative to that
executed endpoint.

`reconstructed_preview.json` is a new private pickup preview, not a
recovered copy of the executed goal. The arm's maximum difference from its
reconstructed pregrasp target was 0.000708223 rad and the FK tool-position
difference was 0.100741 mm. The new preview reported effectively zero
minimum combined transit/descent clearance, as the collision checker
includes permitted grasp contact; it is not a measurement of the original
descent. `trace_summary.json` records first and last joint errors against
both the current controller reference and the reconstructed target.

The temporary `one_cycle.py` records endpoint targets and per-joint errors,
and waits up to 5 seconds for free-space moves to remain within 0.002 rad
for 0.5 seconds. It records 0.1-second settling samples and FK errors. It
has only been syntax checked; it has not been run. No recovery or cycle was
run because the original endpoint needed for the requested gate is missing.
