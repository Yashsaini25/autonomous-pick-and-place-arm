import json
from pathlib import Path
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory
HERE=Path(__file__).parent;limits=[(-1.5708,1.5708),(-.3491,.7854),(-1.309,1.309),(-.7854,.7854),(-1.5708,1.5708)];rows=[]
for variant in 'BCD':
 for f in sorted(HERE.glob(f'private{variant}_reproduce_*_bins.jsonl')):
  for l in f.read_text().splitlines():
   e=json.loads(l)
   if e.get('event')!='candidate_finished' or not e['valid']:continue
   paths=sorted(HERE.glob(f"private{variant}_trajectory_{e['sample']:02}_bins_{e['candidate']:02}_*.cdr"));outside=[];arm_paths=0
   for path in paths:
    t=deserialize_message(path.read_bytes(),JointTrajectory)
    if list(t.joint_names)!=[f'joint_{i}' for i in range(1,6)]:continue
    arm_paths+=1
    for i,point in enumerate(t.points):
     for j,q in enumerate(point.positions):
      if q<limits[j][0]-1e-6 or q>limits[j][1]+1e-6:outside.append({'path':path.name,'waypoint':i,'joint':j+1,'value':q})
   rows.append({'variant':variant,'sample':e['sample'],'candidate':e['candidate'],'arm_paths':arm_paths,'outside_original_waypoints':outside})
(HERE/'valid_plan_bounds.json').write_text(json.dumps(rows,indent=2)+'\n');print('plans',len(rows),'with out-of-original waypoints',sum(bool(r['outside_original_waypoints']) for r in rows))
