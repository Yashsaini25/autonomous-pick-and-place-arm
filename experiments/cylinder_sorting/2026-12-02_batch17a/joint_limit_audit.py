"""Document model limits and candidate margins; no simulator access."""
from pathlib import Path
import json,math,xml.etree.ElementTree as ET
HERE=Path(__file__).parent;ROOT=HERE.resolve().parents[2];base=ROOT/'src/six_dof_robot_description/urdf';report={'source_variants':{},'candidates':[],'notes':[]}
for name in ('robot_fourbar_moveit.urdf','robot_fourbar_moveit_gazebo.urdf'):
 root=ET.parse(base/name).getroot();d={}
 for i in range(1,6):
  j=root.find(f"joint[@name='joint_{i}']");lim=j.find('limit').attrib.copy();lim.update(lower_deg=math.degrees(float(lim['lower'])),upper_deg=math.degrees(float(lim['upper'])));d[f'joint_{i}']=lim
 report['source_variants'][name]=d
limits=report['source_variants']['robot_fourbar_moveit.urdf']
for f in sorted(HERE.glob('reproduce_*_bins.jsonl')):
 if 'no_bins' in f.name:continue
 for line in f.read_text().splitlines():
  e=json.loads(line)
  if e.get('event')!='candidate_finished':continue
  q=e['ik_rad'];m=[min(q[i]-float(limits[f'joint_{i+1}']['lower']),float(limits[f'joint_{i+1}']['upper'])-q[i]) for i in range(5)]
  report['candidates'].append({'sample':e['sample'],'candidate':e['candidate'],'valid_pickup':e['valid'],'joint_rad':q,'limit_margin_deg':[math.degrees(x) for x in m],'joint2_pickup_cap_margin_deg':41.96-math.degrees(q[1])})
report['notes']=['Joint 2 41.96-degree pickup cap is stricter than +45-degree URDF limit.', 'MoveIt joint_limits.yaml sets all five joint maximum velocities to 0.5 rad/s and accelerations to 1.0 rad/s^2, with no position or effort overrides.', 'Gazebo and MoveIt source joint 1 effort differs 10 versus 1; joint position limits and origins match.', 'Current URDF limits are approximations and cannot establish mechanical or actuator limits.', 'Gazebo SDF converted from source matches Gazebo URDF; live world export has unresolved robot include, so expanded active robot limits are unverified.']
(HERE/'joint_limit_audit.json').write_text(json.dumps(report,indent=2)+'\n');print('candidate records',len(report['candidates']))
