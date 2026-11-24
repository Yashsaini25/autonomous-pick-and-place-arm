# Gripper reopen and staged return

- [Closure error plot](closure_error.svg) shows all six controller errors
  from the [prior no-contact closure trace](../2026-11-24_gripper_no_contact/gripper_controller_trace.csv).
  Error is commanded minus measured position. The vertical marker shows
  the 0.850 s cancellation trigger.
- [Reopen trace](gripper_reopen_trace.csv) records the six-joint controller
  state at approximately 100 Hz in simulation time, with wall and simulation
  timestamps. Elapsed phase time starts at the first sample in each phase.
  The 4 s reopen ran with the arm stationary and the cube still seated.
