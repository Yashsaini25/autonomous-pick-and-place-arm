"""Report place trials, the azimuth fit, and private wrist screening."""
import csv
import math
from collections import defaultdict,Counter
from pathlib import Path

HERE=Path(__file__).resolve().parents[1]


def read(name):
    path=HERE/name
    if not path.exists():return []
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


baseline=defaultdict(list)
for r in read('../workspace_preview.csv'):
    if r['position']!='saved':baseline[r['position']].append(r)

rows=[]
for name,v in baseline.items():
    row=v[0];az=math.degrees(math.atan2(float(row['y_m']),float(row['x_m'])))
    lo=[float(r['jaw_min_deg']) for r in v if r['jaw_min_deg']]
    hi=[float(r['jaw_max_deg']) for r in v if r['jaw_max_deg']]
    rows.append((name,az,(min(lo)+max(hi))/2 if lo else None,
                 f'{min(lo):.2f}° to {max(hi):.2f}°' if lo else 'no clear band'))
dest_az=math.degrees(math.atan2(.070,.135))
places=read('raw/place_results.csv')
resumed={r['trial']:r for r in read('raw/place_trial5_resume.csv')}
places=[resumed.get(r['trial'],r) for r in places]
if places:
    with (HERE/'place_results_final.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,places[0].keys(),lineterminator='\n')
        writer.writeheader()
        writer.writerows(places)
live_dest=[float(r['release_jaw_yaw_deg']) for r in places if r.get('release_jaw_yaw_deg')]
if live_dest:
    rows.append(('destination',dest_az,sum(live_dest)/len(live_dest),
                 f'actual release mean of {len(live_dest)} trial(s)'))
else:
    rows.append(('destination',dest_az,-36.,'one open vertical approach in the original private 35 mm support model'))

fits=[(a,b) for _,a,b,_ in rows if b is not None]
ma=sum(x for x,y in fits)/len(fits);mb=sum(y for x,y in fits)/len(fits)
slope=sum((x-ma)*(y-mb) for x,y in fits)/sum((x-ma)**2 for x,y in fits)
offset=mb-slope*ma
lines=['# Place trials and wrist studies','','## A. Azimuth fit','',
       'World jaw headings use the midpoint of each available open-approach band. The destination is a single site '
       'and is identified separately below. Sites without a clear band have no response for the fit.',
       '',f'Available-site least squares fit ({len(fits)} sites): '
       f'jaw yaw = {slope:.3f} × azimuth {offset:+.2f}°. '
       f'With slope fixed at one, the fitted offset is {mb-ma:+.2f}°.',
       '', '| Site | Azimuth | Jaw data | Jaw used | Difference from azimuth − 65° |',
       '|---|---:|---|---:|---:|']
for site,az,value,band in rows:
    lines.append(f'| {site} | {az:.2f}° | {band} | '+
                 (f'{value:+.2f}° | {value-az+65:+.2f}° |' if value is not None else '— | — |'))
ring=defaultdict(list)
for r in read('azimuth_ring.csv'):
    ring[r['position']].append(r)
lines.extend(['','Ring test uses the 155 mm radius, azimuths 40°–90° at 5° spacing, and integer cube yaw samples '
              'near the predicted band. Yaws are folded into [−45°, 45°). '
              'Pass requires pad angles ≤1.6°, each edge distance ≥4 mm, and a complete model preview. '
              'The yaw search is local to the fitted band.',
              '', '| Azimuth | Cube yaw samples completed | Passing cube yaws mod 90° |',
              '|---:|---:|---|'])
for az in range(40,91,5):
    rr=ring.get(f'az{az}',[])
    ok=[int(r['cube_yaw_deg']) for r in rr if r['passing_grasp']=='yes']
    lines.append(f'| {az}° | {len(rr)}/9 | '+(', '.join(f'{y:+d}°' for y in ok) or '—')+' |')
lines.extend(['','## B. Private wrist roll','',
              'The private URDF inserts an approach-axis revolute joint between link_5 and the gripper assembly, '
              'with ±90° limits and zero motion at the original geometry. The prototype checks collision geometry, '
              'not actuator packaging, strength, cable routing, or grasp force. The private search uses several seeds, '
              'sampled approach, closure and lifts, and a bounded local joint-space transit. '
              'Its transit search differs from the production MoveIt transit. A failed search is not proof of unreachability.',
              '', '| Site | Wrist rows evaluated | Production full passes on 5° grid | Private wrist full passes |',
              '|---|---:|---|---|'])
wr=defaultdict(list)
shards=read('raw/private_wrist_grid_0.csv')+read('raw/private_wrist_grid_1.csv')
for row in shards or read('raw/private_wrist_screen.csv'):wr[row['site']].append(row)
base_rows=read('../workspace_preview.csv')
for site in ['saved',*baseline]:
    previous=[int(r['cube_yaw_deg']) for r in base_rows
              if r['position']==site and r['tilt_deg']=='0' and r['passing_grasp']=='yes']
    rr=wr.get(site,[])
    actual=[int(r['cube_yaw_deg']) for r in rr if r['result']=='pass']
    vals=lambda a: ', '.join(f'{v:+d}°' for v in a) or '—'
    lines.append(f'| {site} | {len(rr)}/19 | {vals(previous)} | {vals(actual)} |')
if wr:
    counts=Counter(r['result'] for rr in wr.values() for r in rr)
    combined=[r for site in ('saved',*baseline) for r in
              sorted(wr.get(site,[]),key=lambda x:int(x['cube_yaw_deg']))]
    if combined:
        with (HERE/'private_wrist_grid.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,combined[0].keys(),lineterminator='\n')
            writer.writeheader()
            writer.writerows(combined)
    lines.extend(['',f'Private counts: {dict(counts)}.',
                  'The resumed grid checks at most two full-path finalists per yaw and uses nearby passing solutions as seeds. '
                  'Verified geometry passes from the first worker are retained. Its scenes could include the additional destination '
                  'obstacle. The two resumed workers omit the destination to match the original workspace fixtures.'])
lines.extend(['','## Gazebo placement outcomes','',
              'Relative yaw is cube yaw minus jaw yaw folded into [−45°, 45°). Placement XY error is measured from the '
              'destination center; footprint margin is the minimum settled margin on the 60 mm support.',
              '', '| Trial | Pickup yaw (°) | First rise (mm) | Total rise (mm) | Pick relative yaw (°) | Release relative yaw (°) | XY error (mm) | Footprint margin (mm) | Outcome |',
              '|---|---:|---:|---:|---:|---:|---:|---:|---|'])
def val(r,k):
    return f'{float(r[k]):.3f}' if r.get(k) else '—'
for r in places:
    cols=[r['trial'],r['target_pick_yaw_deg'],
          *[val(r,k) for k in ('first_rise_mm','total_rise_mm','pick_relative_yaw_deg',
                              'release_relative_yaw_deg','xy_error_mm','footprint_margin_mm')],
          r['outcome']]
    lines.append('| '+' | '.join(cols)+' |')
for r in places:
    if r['notes']:
        lines.append(f"\n- Trial {r['trial']}: {r['notes']}")
success=[float(r['xy_error_mm']) for r in places if r['outcome']=='pass']
if success:
    lines.append(f'\n{len(success)}/{len(places)} logged trials passed. Mean XY error {sum(success)/len(success):.3f} mm, '
                 f'maximum {max(success):.3f} mm.')
lines.append('')
(HERE/'place_and_wrist_report.md').write_text('\n'.join(lines))
