"""Summarize the available measurements and plot each outcome."""
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
PREVIEW = HERE / 'phase0.jsonl'
RESULTS = HERE / 'results.csv'
rows = list(csv.DictReader(RESULTS.open())) if RESULTS.exists() else []
preview = [json.loads(line) for line in PREVIEW.read_text().splitlines()] if PREVIEW.exists() else []
batch2 = [r for r in rows if r['trial'].startswith('B2.')]
lines = ['# Gazebo yaw sweep', '', f'{len(preview)}/9 preview layouts. '
         f'{len(rows)-len(batch2)} Batch 1 rows and {len(batch2)}/10 Batch 2 rows logged.',
         '', '## Phase 0 — saved cube center and hypothetical ready arm', '',
         '| Cube yaw | Face and passing heading | Jaw-axis yaw |', '|---:|---|---|']
jaw = []
for pose in preview:
    passed = [c for c in pose['candidates'] if 'rejection' not in c]
    jaw.extend(c['jaw_axis_yaw'] for c in passed)
    lines.append(f"| {pose['cube_yaw']:+g}° | " +
                 (', '.join(f"{c['face']} {c['heading']:+g}°" for c in passed) or 'None') +
                 ' | ' + ', '.join(f"{c['jaw_axis_yaw']:+.2f}°" for c in passed) + ' |')
if jaw:
    lines.extend(['', f'{len(jaw)} passing headings span {min(jaw):+.2f}° to {max(jaw):+.2f}°. '
                  f'Maximum departure from −2.5° is {max(abs(y + 2.5) for y in jaw):.2f}°.'])
lines.extend(['', '## Live trials', '', '| Trial | Cube yaw (°) | Max pad angle | Min edge distance | First rise (mm) | Total rise (mm) | Release clearance (mm) | Release yaw (°) | Outcome |',
              '|---|---:|---:|---:|---:|---:|---:|---:|---|'])
def num(row, key, digits=3):
    return f'{float(row[key]):.{digits}f}' if row.get(key) else '—'
def measured(row):
    return float(row['cube_yaw_measured'])
def pad(row):
    return max(float(row['pad_angle_f1']),float(row['pad_angle_f2']))
def edge(row):
    return min(float(row['edge_dist_f1_mm']),float(row['edge_dist_f2_mm']))
for row in rows:
    lines.append(f"| {row['trial']} | {num(row,'cube_yaw_measured')} | " +
                 (f'{pad(row):.3f}° | {edge(row):.3f} mm' if row.get('pad_angle_f1') else '— | —') +
                 f" | {num(row,'rise_5mm_mm')} | {num(row,'rise_total_mm')} | "
                 f"{num(row,'clearance_after_lowering_mm')} | {num(row,'yaw_after_lowering_deg')} | {row['outcome']} |")
success = [row for row in rows if row['outcome']=='pass']
fail = [row for row in rows if row['outcome'] in ('failed first lift','failed full lift','failed lift')]
lines.extend(['', '## Observed window and thresholds', ''])
if success:
    lines.append(f'{len(success)} successful trial(s) at measured yaws ' +
                 ', '.join(f'{measured(r):+.2f}°' for r in success) +
                 '. The extremes only bound the observed passing points. Unmeasured and rejected yaws can fall between them.')
else:
    lines.append('No completed successful lift in this batch. A success window cannot be estimated.')
if success and fail:
    lines.append(f'Among {len(success)} passes and {len(fail)} completed failures, '
                 f'the largest passing pad misalignment was {max(map(pad,success)):.2f}° and the '
                 f'smallest passing edge distance was {min(map(edge,success)):.2f} mm.')
    for label,win,loss,units in [
            ('Maximum pad angle',max(map(pad,success)),min(map(pad,fail)),'°'),
            ('Minimum edge distance',min(map(edge,success)),max(map(edge,fail)),' mm')]:
        separates = win < loss if label.startswith('Maximum') else win > loss
        lines.append(f'- {label}. A provisional separator at {(win+loss)/2:.2f}{units} separates these observations only.'
                     if separates else f'- {label}. The pass and fail observations overlap, so there is no single separating threshold.')
else:
    lines.append('A threshold requires both observed holds and observed slips. Planning and closure rejections are not measured slips.')
lines.extend(['', '### Earlier data — different cube positions and prior grasp trials', '',
              '| Earlier trial | Cube yaw | Heading | Max modeled pad angle | Min modeled edge distance | Measured 5 mm test |',
              '|---|---:|---:|---:|---:|---|',
              '| Reference pass | −4.00° | +1.50° | 1.59° | 7.78 mm | 4.999 mm rise |',
              '| −7° heading failure | +4.95° | −7.00° | 7.97° | 0.21 mm | 0.035 mm rise |',
              '', 'Each earlier entry is one trial. The reference is a confirmed 5 mm hold and is separate from the full-lift count above.',
              '', '## Batch status', '',
              'Batch 1 stopped after a successful lift at −2° when the reset detected 1.710 mm clearance before release. '
              'Its three −2.5° trials used the original closure limit and stopped before lifting.'])
for r in batch2:
    if 'batch stopped:' in r['notes']:
        lines.append(f"Batch 2 stopped at {r['trial']}. {r['notes']}")
log = HERE / 'batch2.log'
if log.exists():
    for line in log.read_text(errors='replace').splitlines():
        if line.startswith('Restored yaw '):
            lines.append(f'Batch 2 completed with the arm ready and the cube restored to {float(line.split()[-1]):.2f}°.')
(HERE/'summary.md').write_text('\n'.join(lines)+'\n')
categories={'pass':(1,'#168046'),'failed first lift':(0,'#be3232'),'failed full lift':(0,'#be3232'),'failed lift':(0,'#be3232'),
            'no valid grasp':(-1,'#77558c'),'batch stopped':(-1,'#77558c'),'closure check blocked lift':(-1,'#77558c')}
svg=['<svg xmlns="http://www.w3.org/2000/svg" width="900" height="275" viewBox="0 0 900 275">',
     '<rect width="900" height="275" fill="white"/>',
     '<g font-family="sans-serif" font-size="12" fill="#202a34">']
for i,(title,get,lo,hi) in enumerate([('Measured cube yaw (degrees)',measured,-9,9),
                                      ('Maximum finger pad angle (degrees)',pad,0,max([9.]+[pad(r)+1 for r in rows if r.get('pad_angle_f1')]))]):
    left=104+445*i
    for y,label in ((65,'Pass'),(115,'Lift failed'),(165,'No lift result')):
        svg.append(f'<text x="{left-8}" y="{y+4}" text-anchor="end">{label}</text><line x1="{left}" y1="{y}" x2="{left+300}" y2="{y}" stroke="#ccd5dd"/>')
    for tick in range(5):
        svg.append(f'<text x="{left+75*tick}" y="190" text-anchor="middle">{lo+(hi-lo)*tick/4:.1f}</text>')
    svg.append(f'<text x="{left+150}" y="218" text-anchor="middle">{title}</text>')
    for r in rows:
        if not r.get('cube_yaw_measured') or (i and not r.get('pad_angle_f1')) or r['outcome'] not in categories:
            continue
        y,color=categories[r['outcome']]
        x=left+300*(get(r)-lo)/(hi-lo)
        svg.append(f'<circle cx="{x}" cy="{115-50*y}" r="5" fill="{color}" fill-opacity=".7"><title>{r["trial"]}</title></circle>')
svg.append('</g></svg>')
(HERE/'outcomes.svg').write_text('\n'.join(svg))
