"""Focused readback and retry tests; no ROS or Gazebo mutations."""
import scene_reconcile as r
class Clock:
 def __init__(self):self.t=0
 def clock(self):return self.t
 def sleep(self,x):self.t+=x

def case(sequence,reply,success):
 c=Clock();calls=[];events=[];seq=iter(sequence)
 def read():
  x=next(seq,None)
  if isinstance(x,Exception):raise x
  return x
 try:result=r.remove_once(read,lambda x:calls.append(x) or reply,7,record=events.append,clock=c.clock,sleep=c.sleep,timeout=1.5)
 except RuntimeError:
  assert not success
 else:assert success and result['confirmed_reply']==reply
 assert calls==[7]
 return events
case([7,None],True,True)
case([7,7,7,None],True,True)
case([7,r.ReadbackUnavailable('read failed'),None],False,True)
case([7,7,7,7,7],False,False)
assert r.remove_once(lambda:None,lambda _:False,None)['already_absent']
state={'moveit':True,'calls':0}
def remove():state.update(moveit=False,calls=state['calls']+1);return True
r.reconcile_absent(lambda:None,lambda:state['moveit'],remove)
r.reconcile_absent(lambda:None,lambda:state['moveit'],remove)
assert state['calls']==1
try:r.reconcile_absent(lambda:(_ for _ in ()).throw(RuntimeError('read failed')),lambda:True,remove)
except RuntimeError:pass
else:raise AssertionError('Failed readback treated as empty')
try:r.spawn_once(lambda:None,lambda:True,7)
except RuntimeError as error:assert 'pending' in str(error)
else:raise AssertionError('Spawn accepted with unresolved removal')
try:r.wait_for(lambda:(_ for _ in ()).throw(RuntimeError('memory is below 1 GiB')),lambda _:True)
except RuntimeError as error:assert 'memory' in str(error)
else:raise AssertionError('Mandatory stop was swallowed by readback retry')
print('confirmed, delayed, unconfirmed, failed readback and idempotent removal: PASS')
