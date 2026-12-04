# Batch 19 continuation review

- [Current campaign report](REPORT.md)
- [Trial 9 diagnosis and reconstruction evidence](DIAGNOSIS.md)
- [Combined per-trial results and exact input order](presentation/trials.csv)
- [Machine-readable denominators, intervals and time accounting](presentation/summary.json)
- [Frozen sampling manifest](presentation/batch19_samples.csv)
- [Reliability chart](presentation/success_rates.svg) and [cycle timing chart](presentation/cycle_times.svg)
- [Existing 49-coordinate workspace data](presentation/workspace_feasibility.csv) and [map](presentation/workspace_feasibility.svg)
- [Controller tuning comparison](presentation/controller_tracking.svg) and [mass and actuator comparison](presentation/mass_and_effort.svg)
- [Robot specification, architecture and demonstration instructions](presentation/SYSTEM_AND_DEMO.md)
- [Original nine-attempt report](../2026-12-04_batch19/REPORT.md)
- [Continuation evidence archive](continuation_evidence.tar.gz)

The workspace map is the original planning-evidence snapshot. The combined
trial CSV has the current physical and protocol outcomes. All findings are
from Gazebo or private MoveIt planning. The sessions were headless.

The evidence archive preserves the continuation journal, trial results,
traces, private planning diagnostics, identity ledger, configuration and
shutdown record under `run/`. Memory records omit process command text.
