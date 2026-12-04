# Major-project presentation evidence

The fixed Batch 19 schedule stopped after nine attempts. Five passed the
complete protocol and seven physically sorted in Gazebo. Four authorized
recoveries were consumed. Trials 10–20 remained unattempted.

| Evidence | Files |
| --- | --- |
| Reliability and methodology | [Trial CSV](trials.csv), [full analysis](../REPORT.md), [summary JSON](summary.json), [frozen manifest](batch19_samples.csv), [unattempted coordinates](unattempted.csv), [methodology](METHODOLOGY.md) |
| Reliability chart | [Observed proportions with Wilson intervals](success_rates.svg) |
| Workspace | [Coordinate map](workspace_feasibility.svg), [planning feasibility CSV](workspace_feasibility.csv) |
| Timing | [Development and Batch 19 chart](cycle_times.svg), [development timing data](development_cycle_times.csv) |
| Controls and hardware model | [Tracking comparison](controller_tracking.svg), [mass and effort panel](mass_and_effort.svg), [robot specifications](SYSTEM_AND_DEMO.md#robot-specifications), [runtime record](runtime_configuration.json) |
| Reproduction and design | [Software architecture, engineering results and demonstration](SYSTEM_AND_DEMO.md) |
| Raw evidence | [Trial, guard and private-planning archive](../evidence.tar.gz) |

The measured rates are simulator results. The workspace graphic distinguishes
private planning feasibility from physical sort outcomes in the companion CSV.
The historical planning panel uses a different model configuration. Batch 19
ran headlessly and has no Gazebo or RViz screenshot. The figures use saved
trace data and recorded development results.
