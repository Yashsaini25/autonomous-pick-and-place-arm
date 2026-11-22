"""Render the offline study tables and workspace/yaw plots."""
import csv
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
with (HERE/'workspace_preview.csv').open(newline='') as file:
    groups=defaultdict(list)
    for row in csv.DictReader(file):
        groups[row['position']].append(row)


def rang(row):
    return (f"{float(row['jaw_min_deg']):+.2f} to {float(row['jaw_max_deg']):+.2f}"
            if row.get('jaw_min_deg') else '—')


def passes(rows):
    return ', '.join(f"{int(r['cube_yaw_deg']):+d}°" for r in rows if r['passing_grasp']=='yes') or 'None'


def margin(rows):
    values=[float(r['support_buffer_mm']) for r in rows if r['support_buffer_mm']]
    return f'{min(values):g}–{max(values):g} mm' if values else '—'


lines=['# Preview of jaw yaw and approach tilt','',
       'Yaw is in world coordinates. Approach tilt is the angle of the 40 mm vertical-span approach line from vertical. '
       'The tool jaw target stays horizontal. A tilted path is not a command to tilt the gripper.',
       '',
       'The bounded search uses a 5° jaw-heading grid over 360°, with 0.5° refinement within 5° of accepted coarse IK. '
       'Tilted paths sample twelve azimuths at 30° intervals. The table range uses sampled clear open approaches '
       'from a centered grasp, before closing. It gives extrema, not a guarantee that every angle between them passes. '
       'A passing grasp additionally meets both 1.6° pad limits and both 4 mm edge distances at the commanded closure, '
       'and passes the timed approach, closure, both modeled lifts, and MoveIt plan-only transit. '
       'It does not establish contact force or a physically verified pick.',
       '',
       '## A. Saved position',
       '',
       '| Cube yaw | 0° tilt jaw yaw | 10° tilt jaw yaw | 20° tilt jaw yaw | 30° tilt jaw yaw | Passing tilts |',
       '|---:|---|---|---|---|---|']
saved=groups.get('saved',[])
for yaw in range(-45,46,5):
    rows={int(r['tilt_deg']):r for r in saved if int(r['cube_yaw_deg'])==yaw}
    lines.append('| '+f'{yaw:+d}° | '+' | '.join(rang(rows.get(t,{})) for t in (0,10,20,30))+
                 ' | '+(', '.join(f'{t}°' for t,r in rows.items() if r['passing_grasp']=='yes') or '—')+' |')
lines.extend(['','| Tilt | Yaws with full pass | Yaws with open approach | Support buffer on passing approaches |',
              '|---:|---|---:|---:|'])
for t in (0,10,20,30):
    rows=[r for r in saved if int(r['tilt_deg'])==t]
    lines.append(f"| {t}° | {passes(rows)} | {sum(bool(r['jaw_min_deg']) for r in rows)}/{len(rows)} | {margin(rows)} |")
lines.extend(['','The support buffer is the largest tested per-face expansion that remained clear along the chosen approach. '
              'The discrete buffers are 0.5, 1, 2, 4, and 8 mm. A 0 mm entry means the unexpanded support cleared the sampled path '
              'and the first expansion did not. It measures clearance to the support, not grasp quality.'])
control = HERE/'tilt_reference.csv'
if control.exists():
    lines.extend(['','### Reference checks between the 5° samples','',
                  '| Cube yaw | Jaw target | Tilt | IK directions | Clear directions | Best support buffer (mm) | Full pass |',
                  '|---:|---:|---:|---:|---:|---:|---|'])
    with control.open(newline='') as file:
        for r in csv.DictReader(file):
            denom = 1 if r['tilt_deg']=='0' else 12
            lines.append(f"| {r['cube_yaw_deg']}° | {r['jaw_target_deg']}° | {r['tilt_deg']}° | "
                         f"{r['azimuth_ik_pass']}/{denom} | {r['azimuth_open_pass']}/{denom} | "
                         f"{r['largest_support_buffer_mm'] or '—'} | {r['full_grasp_pass']} |")
lines.extend(['', '## B. Workspace grid, vertical approach','',
              'Radii are 125, 155 and 185 mm. World azimuths are 56°, 67° and 78°. '
              'Radial spacing is 30 mm and azimuthal spacing is about 24–35 mm along the corresponding arc. '
              'Each private scene uses one pickup support at the tested XY position with the same height and size as the saved support.',
              '',
              '| Site | World XY (m) | Sampled yaw range across open approaches | Cube yaws with full pass |',
              '|---|---|---|---|'])
for site,rows in groups.items():
    if site=='saved':continue
    first=rows[0]
    lo=[float(r['jaw_min_deg']) for r in rows if r['jaw_min_deg']]
    hi=[float(r['jaw_max_deg']) for r in rows if r['jaw_max_deg']]
    band=f'{min(lo):+.2f}° to {max(hi):+.2f}°' if lo else 'None sampled'
    lines.append(f"| {site} | ({float(first['x_m']):.4f}, {float(first['y_m']):.4f}) | {band} | {passes(rows)} |")
lines.extend(['','See [row-level data](workspace_preview.csv) for the yaw range at every site and cube yaw.',
              'An empty result is a rejection in this sampled search. It does not establish that a site or yaw is unreachable.',
              'The [position-only diagnostic](workspace_position_reach.log) reached all nine cube centers within 0.03 mm. '
              'At 125 mm the horizontal-jaw contact IK existed, but no sampled descent passed. At 185 mm there was no '
              'sampled horizontal-jaw contact solution under the grasp solver limits. Neither result is a blanket workspace limit.',
              ''])
refined = HERE/'workspace_refinement.csv'
if refined.exists():
    with refined.open(newline='') as file:
        for row in csv.DictReader(file):
            lines.append(f"Between-grid check at {row['position']}, cube yaw {row['cube_yaw_deg']}°: "
                         f"full preview {row['passing_grasp']}, open approach yaw {rang(row)}.")
(HERE/'workspace_preview_report.md').write_text('\n'.join(lines))

svg=['<svg xmlns="http://www.w3.org/2000/svg" width="940" height="460" viewBox="0 0 940 460">',
     '<rect width="100%" height="100%" fill="#fff"/>',
     '<g font-family="sans-serif" font-size="13" fill="#1d2d3f">',
     '<text x="32" y="32" font-size="19">Modeled grasp screening by site and cube yaw</text>',
     '<text x="32" y="55">Green: full pass   Blue: open approach only   Gray: no open approach found</text>']
names=['saved 0°','saved 10°','saved 20°','saved 30°']+[f'R{r}A{a}' for r in (1,2,3) for a in (1,2,3)]
for i,name in enumerate(names):
    data=([r for r in groups['saved'] if r['tilt_deg']==name.split()[1][:-1]]
          if name.startswith('saved') else groups.get(name,[]))
    by={int(r['cube_yaw_deg']):r for r in data}
    y=93+i*25
    svg.append(f'<text x="32" y="{y+15}">{name}</text>')
    for j,yaw in enumerate(range(-45,46,5)):
        x=150+j*39;row=by.get(yaw,{})
        color=('#15815b' if row.get('passing_grasp')=='yes' else '#609bcf' if row.get('jaw_min_deg')
               else '#d6dae1' if row else '#fff')
        if i==0:svg.append(f'<text x="{x+15}" y="84" text-anchor="middle">{yaw}</text>')
        svg.append(f'<rect x="{x}" y="{y}" width="32" height="19" rx="2" fill="{color}" stroke="#eff1f5"><title>{name} yaw {yaw}°</title></rect>')
svg.append('</g></svg>')
(HERE/'workspace_yaw_windows.svg').write_text('\n'.join(svg))

# Plot how the signed jaw heading band shifts between absolute workspace sites.
bands = []
for name in names:
    rows = ([r for r in groups['saved'] if r['tilt_deg']==name.split()[1][:-1]]
            if name.startswith('saved') else groups.get(name,[]))
    lows = [float(r['jaw_min_deg']) for r in rows if r['jaw_min_deg']]
    highs = [float(r['jaw_max_deg']) for r in rows if r['jaw_max_deg']]
    bands.append((name, min(lows), max(highs)) if lows else (name, None, None))
low = min([-45]+[a for _,a,b in bands if a is not None])
high = max([45]+[b for _,a,b in bands if b is not None])
def xaxis(value):
    return 148 + 720*(value-low)/(high-low)

svg=['<svg xmlns="http://www.w3.org/2000/svg" width="940" height="470" viewBox="0 0 940 470">',
     '<rect width="100%" height="100%" fill="#fff"/>',
     '<g font-family="sans-serif" font-size="13" fill="#1d2d3f">',
     '<text x="32" y="32" font-size="19">Jaw heading bands along clear open approaches</text>',
     '<text x="32" y="55">World yaw extrema across sampled cube orientations (degrees)</text>']
for tick in range(int(low//10)*10,int(high)+1,10):
    if tick < low:continue
    x=xaxis(tick)
    svg.append(f'<line x1="{x}" x2="{x}" y1="81" y2="420" stroke="#d6dae1"/>')
    svg.append(f'<text x="{x}" y="75" text-anchor="middle">{tick}°</text>')
for i,(name,a,b) in enumerate(bands):
    y=96+25*i
    svg.append(f'<text x="32" y="{y+4}">{name}</text>')
    if a is None:
        svg.append(f'<text x="150" y="{y+4}" fill="#677787">No sampled open approach</text>')
    else:
        svg.append(f'<line x1="{xaxis(a)}" x2="{xaxis(b)}" y1="{y}" y2="{y}" stroke="#3183bf" stroke-width="6" stroke-linecap="round"><title>{a:+.2f}° to {b:+.2f}°</title></line>')
svg.append('</g></svg>')
(HERE/'workspace_jaw_bands.svg').write_text('\n'.join(svg))
