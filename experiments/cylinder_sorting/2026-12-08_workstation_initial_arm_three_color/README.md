# Initial-world three-color stationary capture

The local asset-wait variant keeps the clock, phase, PreUpdate, guest
heartbeat and live pose recorders active before simulator launch,
through the existing stationary three-color workload, and until
managed shutdown completes. The workload uses the existing shared
Gazebo readback and validates the live same-iteration observer
before planning. Motion admission stays closed.

After a capture, run `audit.py RUN_DIRECTORY` from the repository
root. The audit uses the recorded monotonic boundaries for startup,
staging, preflight, planning and shutdown. It assigns an interval to
the phase containing its closing observation and records the starting
phase on intervals over 100 ms. DDS omissions are counted between
reported positive publication sequences at each receiver. The count
does not include unobserved sequences before its first or after its
last sample. It keeps publisher, DDS receipt and callback timing
as separate measurements. Shutdown evidence includes the deliberate
pause, when feedback and clock publication are expected to stop.

The optional `--three-color` entry point uses the local
`--initial-arm --wait-for-assets` launcher and workstation observer
preflight and readback changes, along with the same isolated
diagnostic binaries used for prior runs. Reuse the existing
managed-session review and obtain separate live authorization for
each new capture.

Session `20261207T195843Z-55120` passed observer preflight and all three
private plans and return-path checks. It failed full-window freshness.
The longest staging physics gap was 282.015 ms at iteration 52312;
UserCommands took 279.286 ms wall and 267.538 ms CPU during overlapping
fixture and cylinder creation requests. The longest staging arm
DDS-source gap was 366.615 ms. Planning included two consecutive-sequence
arm publication gaps, up to 151.916 ms, and two observer source gaps,
up to 150.166 ms. The guest heartbeat remained below 100 ms. Verified
shutdown preserved all 57 original latches and one new shutdown latch.
The local evidence directory is
`logs/workstation-initial-arm-three-color-live-20261207T195841Z/`.
