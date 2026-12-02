"""Summarize completed motion-free experiments; safe to rerun incrementally."""
import csv,json,collections
from pathlib import Path
P=Path(__file__).parent;OLD=P.parent/'2026-12-01_batch16';rows={int(r['trial']):r for r in csv.DictReader((OLD/'trials.csv').open())}
def experiments(prefix,n):
 f=P/f'{prefix}_{n:02}_bins.jsonl'
 if not f.exists():return 'pending'
 es=[json.loads(l) for l in f.read_text().splitlines() if 'candidate_finished' in l]
 return f"{sum(x['valid'] for x in es)}/{len(es)}"
def pairs(n):
 f=P/'all_trajectory_contacts.jsonl'
 if not f.exists():return 'unavailable'
 c=collections.Counter()
 for l in f.read_text().splitlines():
  r=json.loads(l)
  if r['sample']!=n:continue
  if r.get('mode')=='bins':c.update(set(' / '.join(x.split()[1:3]) for x in r['output'] if x.startswith('contact ')))
 return ', '.join(x for x,_ in c.most_common(3)) or 'none recorded'
lines=['# Batch 17A experiment results','', 'New private reconstructions; not historical trajectories. Candidate success counts denote task_pick passing transit, descent, closure and both lifts, not carry unless separately recorded. Joint-range experiments use a private collision robot model with altered joint limits; plan-only MoveGroup remains configured with original production limits. No physical limits are established.','', '| Sample | Pickup X,Y m | Original outcome | Runtime preview | Baseline pass/tested | Cap 44.96° pass/tested | B/C/D private pass/tested | Recorded-state contact pairs | Baseline carry |','|---:|---|---|---|---:|---:|---|---|---|']
for n in (8,10,12,13,14,16,17,18,19):
 r=rows[n];default=P/f'default_{n:02}.json';default_result=('PASS' if json.loads(default.read_text())['valid'] else 'REJECTED') if default.exists() else 'pending';carry=P/f'carry_{n:02}.json';result=('pass' if json.loads(carry.read_text())['carry_full_preview'] else 'fail') if carry.exists() else 'not established'
 lines.append(f"| {n} | {float(r['pick_x_m']):.5f}, {float(r['pick_y_m']):.5f} | {r['outcome']} | {default_result} | {experiments('reproduce',n)} | {experiments('cap45_reproduce',n)} | {' / '.join(experiments('private'+v+'_reproduce',n) for v in 'BCD')} | {pairs(n)} | {result} |")
lines += ['', 'B: J2 −30° to +60°, J4 ±45°; C: J2 baseline and pickup cap 41.96°, J4 ±60°; D: J2 −30° to +60° and J4 ±60°. These ranges are hypothetical, not mechanically verified. The original joint bounds still apply to the shared MoveGroup transit service, limiting interpretation of candidates outside the original range.', '', 'Pairs above are from reconstructed recorded states in the current scene and captured ACM, which may differ from the original closure ACM. Detailed new descent invalid interpolation indices, states, and C++ contacts for samples 8 and 10 are in trajectory_comparisons.jsonl and trajectory_contacts.jsonl. Same saved sample 8 approach trajectories passed with and without bins; no sample 10 approach was produced for its failed descent candidates.', '', 'The saved-start valid and synthetic obstacle invalid controls and Python/C++ agreement are recorded in overlay_controls.json and validator_comparison.json. Active MoveIt URDF/SRDF matched the workspace source canonically and the active MoveIt package search order includes this workspace first. Padding values were zero and scales one in the captured planning scene. Historical private snapshots remain unavailable.']
lines += ['', '## First passing baseline candidate', '', '| Sample | Yaw deg | IK joints rad | Recorded minimum transit/descent clearance mm | Matching-bin carry |', '|---:|---:|---|---:|---|']
for n in (8,10,12,13,14,16,17,18,19):
 f=P/f'reproduce_{n:02}_bins.jsonl';es=[json.loads(l) for l in f.read_text().splitlines() if 'candidate_finished' in l] if f.exists() else [];valid=[e for e in es if e['valid']];c=P/f'carry_{n:02}.json'
 if not valid:lines.append(f'| {n} | — | no passing candidate | — | not established |');continue
 e=valid[0];q=', '.join(f'{x:.4f}' for x in e['ik_rad']);carry=('pass' if json.loads(c.read_text())['carry_full_preview'] else 'fail') if c.exists() else 'not checked';clear=e.get('clearance_mm');lines.append(f"| {n} | {e['angle_rad']*180/3.141592653589793:.2f} | {q} | {clear if clear is not None else 'unavailable'} | {carry} |")
(P/'RESULTS.md').write_text('\n'.join(lines)+'\n')
