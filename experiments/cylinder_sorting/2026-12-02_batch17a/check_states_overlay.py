"""Bounded separate-process comparisons of saved candidate states; no motion."""
import json,os,re,subprocess,time
from pathlib import Path
HERE=Path(__file__).parent;ROOT=HERE.parents[2]
BIN='/tmp/batch17a-contact-build/private_contact_report'
URDF=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf'
SRDF=ROOT/'src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
def mem():return int(next(l.split()[1] for l in Path('/proc/meminfo').read_text().splitlines() if l.startswith('MemAvailable:')))/1024
with (HERE/'state_comparisons_overlay.jsonl').open('w') as out:
 for sample in (10,12,14,17,18,19):
  states=[f for f in sorted(HERE.glob(f'state_{sample:02}_*_bins.cdr')) if not f.name.endswith('_no_bins.cdr')]
  for f in states:
   row={'sample':sample,'state':f.name,'memory_before_mib':mem(),'results':{}}
   if row['memory_before_mib']<1024:raise RuntimeError('memory below 1 GiB')
   for kind in ('bins','no_bins'):
    t=time.monotonic();path=f if kind=='bins' else f.with_name(f.name.replace('_bins.cdr','_no_bins.cdr'))
    run=subprocess.run([BIN,str(URDF),str(SRDF),str(path)],capture_output=True,text=True,timeout=15)
    lines=run.stdout.splitlines();row['results'][kind]={'exit':run.returncode,'output':lines,'stderr_missing_mesh': 'Failed to open file' in run.stderr,'seconds':time.monotonic()-t}
   row['memory_after_mib']=mem();out.write(json.dumps(row)+'\n');out.flush();os.fsync(out.fileno())
print('candidate-state comparisons complete')
