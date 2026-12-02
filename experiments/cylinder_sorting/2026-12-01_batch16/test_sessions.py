"""Supervisor uses bounded runners and checks each restart boundary."""
import json,tempfile
from pathlib import Path
from unittest.mock import patch
import run_sessions as s
with tempfile.TemporaryDirectory() as directory:
 root=Path(directory);progress=root/'progress.json'
 progress.write_text(json.dumps({'next_sample':6,'in_progress':None,'stopped':None,'automatic_recoveries':0}))
 calls=[]
 def fake(script,*args):
  calls.append((script,args))
  if script=='batch_runner.py' and '--batch' in args:
   state=json.loads(progress.read_text());state['next_sample']=min(21,state['next_sample']+int(args[-1]));progress.write_text(json.dumps(state))
 with patch.object(s,'HERE',root),patch.object(s,'PROGRESS',progress),patch.object(s,'run',fake):s.main()
 batches=[int(args[-1]) for name,args in calls if name=='batch_runner.py' and '--batch' in args]
 assert batches==[3,5,5,5] and all(n<=5 for n in batches)
 assert sum('--boundary-only' in args for name,args in calls)==2*len(batches)
 assert json.loads(progress.read_text())['automatic_recoveries']==0
print('supervisor bounds sessions and checks every restart boundary: PASS')
