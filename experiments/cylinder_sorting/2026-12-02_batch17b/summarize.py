"""Build an incremental, denominator-explicit planning regression report."""
import csv,json,statistics,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'scripts'))
from sorting_layout import load
from sorting_sampler import SortingSampler
sampler=SortingSampler(load()['baskets']);picks=[sampler.draw() for _ in range(30)];rows=[];times={'baseline':[],'improved':[]}
def result(n,mode):
 candidates=[HERE/f'{n:02}_{mode}_finalwide.json',HERE/f'{n:02}_{mode}_final.json',HERE/f'{n:02}_{mode}.json']
 p=next((item for item in candidates if item.exists()),candidates[-1])
 if not p.exists():return None
 d=json.loads(p.read_text());times[mode].append(d.get('wall_s',0));return d
def fmt(d):
 if d is None:return 'not run'
 status='PASS' if d['success'] else ('TIMEOUT' if 'wall budget' in d.get('reason','') else 'REJECTED')
 return status+f" ({d['wall_s']:.1f} s; {d.get('selection',{}).get('examined','unavailable')} candidates)"
lines=['# Batch 17B planning-only regression','', 'Sample indices 1–20 use the original seed 20261129; 21–30 are subsequent deterministic samples, held out from planner development. These are private planning results, not physical sorting outcomes.','', '| Sample | Colour | Pickup X,Y m | Baseline | Improved |','|---:|---|---|---|---|']
for n,pick in enumerate(picks,1):
 b=result(n,'baseline');i=result(n,'improved');rows.append((n,b,i));lines.append(f'| {n} | {pick.color} | {pick.x:.5f}, {pick.y:.5f} | {fmt(b)} | {fmt(i)} |')
for mode,j in [('baseline',1),('improved',2)]:
 records=[r[j] for r in rows if r[j] is not None];passed=sum(d['success'] for d in records);lines+=['',f'{mode.capitalize()}: {passed}/{len(records)} tested; mean planning time {statistics.mean(times[mode]):.1f} s.' if records else f'{mode.capitalize()}: no completed cases.']
paired=[(b,i) for _,b,i in rows if b and i];lines+=['',f'Paired cases: {len(paired)}; baseline passed {sum(b["success"] for b,i in paired)}, improved passed {sum(i["success"] for b,i in paired)}.']
if paired:lines.append(f"Mean paired time difference (improved minus baseline): {statistics.mean(i['wall_s']-b['wall_s'] for b,i in paired):.1f} s.")
with (HERE/'regression_details.csv').open('w',newline='') as stream:
 fields=['sample','mode','colour','pickup_x_m','pickup_y_m','success','distinct_candidates','phases','joint_configuration_rad','grasp_yaw_rad','joint_limit_margin_rad','clearance_mm','wall_s','memory_before_mib','memory_after_mib','rss_before_mib','rss_after_mib','reason']
 writer=csv.DictWriter(stream,fieldnames=fields,lineterminator='\n');writer.writeheader()
 for n,b,i in rows:
  for mode,d in [('baseline',b),('improved',i)]:
   if d is None:continue
   writer.writerow(dict(sample=n,mode=mode,colour=d['color'],pickup_x_m=d['xy'][0],pickup_y_m=d['xy'][1],success=d['success'],distinct_candidates=d.get('selection',{}).get('examined','unavailable'),phases=json.dumps(d.get('phases','unavailable')),joint_configuration_rad=json.dumps(d.get('ik','unavailable')),grasp_yaw_rad=d.get('yaw_rad','unavailable'),joint_limit_margin_rad=json.dumps(d.get('joint_limit_margin_rad','unavailable')),clearance_mm=d.get('clearance_mm','unavailable'),wall_s=d.get('wall_s','unavailable'),memory_before_mib=d.get('memory_before_mib','unavailable'),memory_after_mib=d.get('memory_after_mib','unavailable'),rss_before_mib=d.get('rss_before_mib','unavailable'),rss_after_mib=d.get('rss_after_mib','unavailable'),reason=d.get('reason','')))
lines+=['', 'The improved fast path returns the first complete pickup-and-carry plan. If it fails, the fallback ranks validated alternatives by modeled clearance, joint-limit margin and transit length. Exact historical scenes were not retained. Candidate snapshots and replayed trajectories are saved alongside stage-specific private scenes and bounded checked-state traces for newer rejections. Python MoveIt contact conversion remains unavailable; the separate C++ tool can report contacts on captured scenes. Missing per-phase or clearance fields in early records are unavailable rather than zero.']
(HERE/'REGRESSION.md').write_text('\n'.join(lines)+'\n')
