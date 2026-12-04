"""Exercise OneCycle's production reset preflight and identity propagation."""
from types import SimpleNamespace as S
from pathlib import Path
from unittest.mock import patch
import time
import numpy as np
import one_cycle as w
cycle=w.OneCycle.__new__(w.OneCycle);cycle.cylinder_id='sorting_cylinder_old';cycle.sample_index=5
cycle.reset_to_same_sample=False;cycle.output=Path('/tmp/mock-cycle.json');cycle.gz=S()
cycle.next_pick=S(x=.01,y=.14,color='red');cycle.preview=S(model=None);cycle.record={};cycle.save=lambda:None
cycle.check_pose_feed=lambda:None;cycle.event=lambda event:None
scene=S(robot_state=S(attached_collision_objects=[]),world=S(collision_objects=[S(id=cycle.cylinder_id,pose=None)]))
cycle.node=S(scene=lambda:scene);cycle.joints=lambda s:(np.asarray(w.c.reset.INITIAL),np.zeros(6))
now=time.monotonic();cycle.feedback=S(snapshot=lambda:{'arm_stamp':now,'joint_stamp':now,'gripper_stamp':now,
 'joint_velocity':[0.]*5,'command_velocity':[0.]*5,'measured_velocity':[0.]*5})
events=[]
class Reset:
 def __init__(self,*a):pass
 def remove(self,name):events.append(('remove',name))
 def spawn(self,spec,index):events.append(('spawn',index));return 'sorting_cylinder_unique'
spec=S(color='red',xyz=(.01,.14,.05))
with patch.object(w,'IdentityLedger',lambda *a:None),patch.object(w,'InstanceReset',Reset),\
 patch.object(w,'InstanceBackend',lambda *a,**kwargs:None),patch.object(w,'objects',lambda *a:[spec]),\
 patch.object(w,'load',lambda:{}),patch.object(w.c,'pose',lambda *a:S()),\
 patch.object(w.p,'local_scene',lambda *a:None),patch.object(w.p,'clear',lambda *a:True):
 cycle.respawn_next()
assert events==[('remove','sorting_cylinder_old'),('spawn',7)]
assert cycle.record['reset_complete'] and cycle.record['next_sample']['identity']=='sorting_cylinder_unique'
print('production cycle reset checks and next identity propagation: PASS')
