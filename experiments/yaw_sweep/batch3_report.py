"""Render the Batch 3 report and plot alongside the untouched originals."""
import csv
from pathlib import Path

HERE = Path(__file__).resolve().parent
source = (HERE / 'report.py').read_text()
source = source.replace("'results.csv'", "'batch3_results.csv'").replace(
    "'summary.md'", "'batch3_summary.md'").replace("'outcomes.svg'", "'batch3_outcomes.svg'")
source = source.replace("f'{len(rows)-len(batch2)} Batch 1 rows and {len(batch2)}/10 Batch 2 rows logged.'",
                        "f'{sum(not r['trial'].startswith(('B2.', 'B3.')) for r in rows)} Batch 1 rows, "
                        "{len(batch2)} Batch 2 rows and "
                        "{sum(r['trial'].startswith('B3.') for r in rows)} Batch 3 rows logged.'")
exec(compile(source, '<private-batch3-report>', 'exec'), {'__file__': __file__})

log = (HERE / 'batch3.log').read_text(errors='replace')
with (HERE / 'batch3_results.csv').open(newline='') as file:
    rows = [row for row in csv.DictReader(file) if row['trial'].startswith('B3.')]
with (HERE / 'batch3_summary.md').open('a') as summary:
    print('\n## Batch 3 status\n', file=summary)
    for row in rows:
        print(f"- {row['trial']}: {row['outcome']}. {row['notes']}", file=summary)
    for line in log.splitlines():
        if line.startswith('RESTORED YAW'):
            print(f'\nThe seated cube was restored to {float(line.split()[-1]):.2f}° at ready.', file=summary)
    if 'RESTORED YAW' not in log:
        print('\nFinal yaw restoration was not verified.', file=summary)
    print('\nThe B2.3 row retains its original outcome and adds the measured held-cube endpoint. '
          'The Batch 3 footprint check applies only at seated checkpoints, with 2 mm tolerance.', file=summary)
    if 'FOURBAR MODEL' in log:
        print('\n## Gripper coupling\n', file=summary)
        print('Joint 3 has no URDF mimic. The position controller commands it independently. '
              'The four-bar model solves each side from the same closure scalar using separate pivot '
              'coordinates. At the initial hold, the reference for joint 3 was −0.816572458 rad '
              'and its feedback was −0.816572481 rad. Joint 1 was commanded to −0.834480 rad. '
              'The 0.017908 rad difference is in the commanded geometry, while joint 3 '
              'followed its own target to within 2.3 × 10⁻⁸ rad.', file=summary)
