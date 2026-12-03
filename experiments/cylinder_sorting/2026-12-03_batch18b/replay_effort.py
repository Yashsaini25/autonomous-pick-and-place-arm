"""Exercise the policy against prior isolated feedback; no robot or simulator."""
import json
from pathlib import Path
from effort_monitor import EffortPolicy
HERE=Path(__file__).resolve().parent
out={}
for name in ('hanging_low','hanging_high'):
 data=json.loads((HERE/('case_'+name+'.json')).read_text()); policy=EffortPolicy();counts={};first={}
 for row in data['rows']:
  ref=row.get('reference')
  if not ref or not ref['position'] or not ref['velocity']:continue
  t=row['sim_sec']; sample=dict(joint_stamp=t,arm_stamp=t,position=[row['position']]+[0.]*4,velocity=[row['velocity']]+[0.]*4,wrench=[row['reaction_effort_state']]+[0.]*4,command_position=[ref['position'][0]]+[0.]*4,command_velocity=[ref['velocity'][0]]+[0.]*4,tracking_error=[ref['error_position'][0] if ref.get('error_position') else ref['position'][0]-row['position']]+[0.]*4)
  # Adapt this isolated joint's tested ceiling for the policy, retaining a private copy.
  import effort_monitor
  old=effort_monitor.CEILINGS;effort_monitor.CEILINGS=(data['effort_limit_nm'],1.,1.,.17,.17)
  try:result=policy.evaluate(t,sample)
  finally:effort_monitor.CEILINGS=old
  key=result.get('stop')
  if key:counts[key]=counts.get(key,0)+1;first.setdefault(key,t)
 out[name]={'stop_samples':counts,'first_sim_seconds':first,'feedback_samples':len(data['rows'])}
(HERE/'effort_replay.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=2))
