"""Test fallback after carry rejection, deduplication and stop precedence."""
import sys
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-11-29_open_bins'))
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-11-27_plan_only'))
sys.path.insert(0,str(ROOT/'scripts'))
sys.path.insert(0,str(ROOT/'experiments/yaw_sweep'))
import candidate_planner as m
import drop_preview
class Rejected(RuntimeError):pass
class Collision:
 REMOVE=1
 def __init__(self,id='',operation=0):self.id=id
class State:
 def __init__(self):self.attached_collision_objects=[]
class P:
 GRIPPER=['g']
 def replay(self,*a):pass
 def state_at(self,*a):return State()
 def pose_transform(self,*a):return None
p=P();q0=np.zeros(5);q1=np.array([.1,0,0,0,0]);q2=np.array([.2,0,0,0,0]);calls=[]
def task(node,scene,model,geometry,target,balance):
 calls.append(balance['arm'].tolist());return {'attached':S(object=S(pose=None)),'lifts':[S(points=[S(positions=balance['arm'])])], 'minimum_transit_descent_clearance_mm':float(balance['arm'][0])}
c=S(Rejected=Rejected,cylinder=lambda x,y:S(id=''),scene_with=lambda *a,**k:S(robot_state=None),CollisionObject=Collision,held=S(CUBE_ID='cube',SUPPORT_ID='support'),task_pick=task)
class Geometry:
 current=q0
 def candidates(self,*a):
  for q in (q0,q1,q1,q2):yield (0,True,0,np.array([1,0,0]),q)
 def balance(self,center,candidate,cap):return {'arm':candidate[4],'axis':candidate[3],'angle':0.,'close':.2}
class Kin:
 low=np.full(5,-2.);high=np.full(5,2.)
 def solve(self,*args,**kwargs):return q0
 def fk(self,*args):return (np.ones(3),None,None,None,np.zeros(3),None)
class Preview:
 kin=Kin();seed=q0;cylinder_id='cyl';table=S(id='table');replaced=set();live=S(world=S(collision_objects=[]));initial=State();node=S();model=None;geometry=Geometry()
 def pickup(self,*a):return (None,None,None,None,{'arm':q0})
 def jaw(self,x):return {'g':x}
 def evaluate(self,*a):
  self.n=getattr(self,'n',0)+1
  return ({'full_preview':self.n>1,'reason':'blocked'},None)
with patch.object(drop_preview,'CylinderIK',lambda *a:None):
 preview=Preview();pick,plan,info=m.choose(preview,0,0,[],S(xyz=[0,0,0],yaw=0),c,p,mode='improved')
 assert plan['full_preview'] and info['fallback'] and calls==[q1.tolist(),q2.tolist()]
 assert np.allclose(pick[4]['arm'],q2), 'fallback must prefer greater validated clearance'
 assert c.task_pick is task
 preview=Preview()
 try:m.choose(preview,0,0,[],S(xyz=[0,0,0],yaw=0),c,p,mode='baseline')
 except m.PlanningExhausted:pass
 else:raise AssertionError('baseline must stop after initial carry rejection')
 try:m.choose(Preview(),0,0,[],S(xyz=[0,0,0],yaw=0),c,p,check=lambda:(_ for _ in ()).throw(RuntimeError('mandatory memory stop')))
 except RuntimeError as e:assert 'mandatory memory' in str(e)
 else:raise AssertionError('mandatory stop swallowed')
 class WideKin(Kin):
  def solve(self,center,unused,seed,iterations,closing_axis):self.center=center;self.axis=closing_axis;return q1
  def fk(self,*args):return (self.center,None,None,None,self.axis,None)
 class WideGeometry(Geometry):
  def candidates(self,*args):return iter(())
 class WidePreview(Preview):
  kin=WideKin();geometry=WideGeometry()
 calls.clear();pick,plan,info=m.choose(WidePreview(),0,0,[],S(xyz=[0,0,0],yaw=0),c,p,mode='improved')
 assert info['fallback'] and np.allclose(pick[4]['arm'],q1) and len(calls)==1
print('candidate fallback, deduplication, baseline and stop precedence: PASS')
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import batch_runner
assert batch_runner.classify(m.PlanningExhausted('No plan: private collision check failed'))=='ABORTED'
assert batch_runner.classify(RuntimeError('Unexpected collision')) is None
print('planning rejection and mandatory collision classification: PASS')
