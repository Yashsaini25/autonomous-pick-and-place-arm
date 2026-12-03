"""No-motion tests for pilot selection and use of production reset path."""
import sys
from unittest.mock import patch
import pilot
assert len(pilot.SEQUENCE)==5 and len(set(pilot.SEQUENCE))==5
assert {x.color for x in pilot.samples()}=={'red','green','blue'}
seen=[]
def fake_reset(cycle):
 seen.append((cycle.sample_index,cycle.reset_to_same_sample,cycle.next_pick));cycle.record['reset_complete']=True
cycle=pilot.PilotCycle.__new__(pilot.PilotCycle);cycle.sample_index=7;cycle.pilot_next_sample=14;cycle.pilot_next_pick='known next';cycle.record={};cycle.save=lambda:None
with patch.object(pilot.w.OneCycle,'respawn_next',fake_reset):cycle.respawn_next()
assert seen[-1]==(12,False,'known next') and cycle.sample_index==7
cycle.pilot_next_sample=None
with patch.object(pilot.w.OneCycle,'respawn_next',fake_reset):cycle.respawn_next()
assert seen[-1][0]==19 and cycle.sample_index==7
print('pilot sequence, colour coverage, production reset selection and final removal: PASS')

# A mandatory memory latch takes precedence over a recoverable classification.
import json,tempfile
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import Mock
class FakeCycle:
 def __init__(self,*a,**kw):self.record={};self.models={'current':S()};self.phase='test'
 def run(self):raise RuntimeError('simulated failure')
 def save(self):pass
 def close(self):pass
class StopWatch:
 def check(self):raise RuntimeError('Runner RSS reached the 512 MiB ceiling; mandatory stop.')
backend=S(verify_gazebo=lambda spec:S(),verify_moveit=lambda *a:None)
with tempfile.TemporaryDirectory() as td:
 home=Path(td);state=home/'progress.json';state.write_text(json.dumps({'next_trial':1,'in_progress':None,'stopped':None,'automatic_recoveries':0,'current_identity':'current','results':[]}))
 ledger=S(_load=lambda:{'instances':{'current':{'state':'active'}}});recovery=Mock()
 with patch.object(pilot,'HERE',home),patch.object(pilot,'STATE',state),patch.object(pilot,'LEDGER',home/'id.json'),patch.object(pilot,'preflight'),patch.object(pilot,'IdentityLedger',return_value=ledger),patch.object(pilot,'PilotCycle',FakeCycle),patch.object(pilot,'GazeboNode',return_value=S()),patch.object(pilot.w,'xyz',return_value=[0,0,0]),patch.object(pilot.batch,'boundary_diagnostics',return_value={'rss_mib':1}),patch.object(pilot.batch,'available_mib',return_value=2000),patch.object(pilot.batch,'runner_rss_mib',return_value=100),patch.object(pilot.batch,'classify',return_value='FAILED'),patch.object(pilot.batch,'recover',recovery):
  try:pilot.trial(S(),backend,S(close=lambda:None),StopWatch(),1)
  except RuntimeError as error:assert 'mandatory stop' in str(error)
  else:raise AssertionError('mandatory stop not propagated')
  result=json.loads((home/'result_01.json').read_text());saved=json.loads(state.read_text())
  assert result['outcome']=='ABORTED' and result['physical']=='UNKNOWN' and saved['automatic_recoveries']==0 and saved['stopped']
  recovery.assert_not_called()
print('mandatory stop precedes recovery and preserves aborted result: PASS')

# Unavailable readback is retried and never treated as absence or success.
from scene_reconcile import ReadbackUnavailable
counts={'gazebo':0,'moveit':0}
class Delayed:
 def verify_gazebo(self,spec):
  counts['gazebo']+=1
  if counts['gazebo']==1:raise ReadbackUnavailable('timed out')
  return 'observed'
 def verify_moveit(self,spec,observed):
  assert observed=='observed';counts['moveit']+=1
  if counts['moveit']==1:raise ReadbackUnavailable('not ready')
with patch.object(pilot,'log'):
 assert pilot.verify_spec(Delayed(),S())=='observed'
assert counts=={'gazebo':2,'moveit':2}
print('independent unavailable readbacks retried without assuming absence: PASS')
