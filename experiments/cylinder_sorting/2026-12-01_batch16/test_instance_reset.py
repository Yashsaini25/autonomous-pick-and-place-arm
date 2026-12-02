"""Exercise production reset orchestration with simulated transport outcomes."""
from dataclasses import dataclass
from pathlib import Path
import tempfile
from identities import IdentityLedger
from instance_reset import InstanceReset

@dataclass(frozen=True)
class Spec:
 name:str='sorting_cylinder';color:str='red';xyz:tuple=(0.,0.,.05)
class Backend:
 def __init__(self):self.gz=set();self.mi=set();self.remove_reply=True;self.spawn_reply=True;self.calls=[]
 def gazebo_names(self):return set(self.gz)
 def moveit_names(self):return set(self.mi)
 def remove(self,name):self.calls.append(('remove',name));self.gz.discard(name);return self.remove_reply
 def spawn(self,spec):self.calls.append(('spawn',spec.name));self.gz.add(spec.name);return self.spawn_reply
 def verify_gazebo(self,spec):assert spec.name in self.gz;return spec.xyz
 def add_moveit(self,spec,pose):self.mi.add(spec.name);return True
 def verify_moveit(self,spec,pose):assert spec.name in self.mi
 def remove_moveit(self,name):self.mi.discard(name);return True
with tempfile.TemporaryDirectory() as tmp:
 ledger=IdentityLedger(Path(tmp)/'ledger.json');b=Backend();reset=InstanceReset(b,ledger)
 first=reset.spawn(Spec(),6); assert first in b.gz and first in b.mi
 b.remove_reply=False
 second=reset.reset(first,Spec(),7)
 assert second!=first and first not in b.gz and first not in b.mi
 # A delayed, name-scoped request for the retired identity cannot remove second.
 b.gz.discard(first);assert second in b.gz
 assert ledger._load()['instances'][first]['unresolved_remove']
 reset.remove(first);assert second in b.gz and second in b.mi
 b.spawn_reply=False;reset.remove(second)
 try:reset.spawn(Spec(),8)
 except RuntimeError as exc:assert 'unconfirmed' in str(exc)
 else:raise AssertionError('Unconfirmed spawn did not hold')
 third=next(iter(b.gz));assert third not in (first,second) and third in b.mi
 assert ledger._load()['instances'][third]['unresolved_spawn']
 print('production reset: unconfirmed remove/spawn, stale MoveIt, duplicate removal and name isolation: PASS')
