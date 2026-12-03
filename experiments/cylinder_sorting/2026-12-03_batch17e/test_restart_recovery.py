"""Mock the restart transaction; no simulator process or robot is touched."""
import json,tempfile
from pathlib import Path
from unittest.mock import patch
import restart_recovery as r
class Ledger:
 def __init__(self,*a):self.item={'state':'active','unresolved_spawn':True};self.events=[]
 def _load(self):return {'instances':{r.OLD:self.item}}
 def update(self,name,**kw):self.events.append((name,kw));self.item.update(kw)
 def reserve(self,n):assert n==14;return 'fresh'
class Watch:
 def __init__(self,*a,**kw):pass
 def start(self):pass
 def close(self):pass
 def check(self):pass
with tempfile.TemporaryDirectory() as td:
 p=Path(td)/'progress.json';base={'next_trial':2,'in_progress':None,'automatic_recoveries':0,'stopped':'Spawn or MoveIt add was unconfirmed despite readback','current_identity':r.OLD,'results':[{'trial':1,'outcome':'ABORTED'}]}
 for fail in (True,False):
  p.write_text(json.dumps(base));ledger=Ledger();calls=[]
  def restore(name,watch):
   calls.append(name)
   if fail:raise RuntimeError('simulated restore failure')
  with patch.object(r.pilot,'STATE',p),patch.object(r,'IdentityLedger',return_value=ledger),patch.object(r,'preflight'),patch.object(r,'command'),patch.object(r,'restore_and_return',side_effect=restore),patch.object(r,'process_gone',return_value=True),patch.object(r.subprocess,'check_output',return_value='123\n'),patch.object(r,'MemoryWatch',Watch),patch.object(r,'log'):
   try:r.main()
   except RuntimeError:
    assert fail
   state=json.loads(p.read_text());assert state['automatic_recoveries']==1 and state['results'][0]['outcome']=='ABORTED'
   if fail:assert state['in_progress']=='restart_recovery' and state['stopped']
   else:assert state['in_progress'] is None and state['stopped'] is None and state['current_identity']=='fresh'
print('restart recovery reserves count, preserves outcome and holds on failure: PASS')
