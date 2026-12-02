"""Mock the actual grasp stabilization method; no ROS or Gazebo commands."""
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
import one_cycle as w

class Clock:
    def __init__(self):self.now=0.
    def monotonic(self):return self.now

def run(name,case):
    clock=Clock();base=S(position=S(x=0.,y=0.,z=.05));scene=S(robot_state=None)
    cycle=w.OneCycle.__new__(w.OneCycle);cycle.node=S(scene=lambda:scene)
    cycle.cylinder_id=w.CYLINDER_ID
    cycle.models={w.CYLINDER_ID:base};cycle.arm_hold=None;cycle.held_gripper_target=None
    cycle.record={};cycle.save=lambda:None
    cycle.preview=S(geometry=S(gaps=lambda *args:(-.00005,-.00005)))
    def collision(*args):
        if case=='collision':raise RuntimeError('unexpected collision')
        if case=='orientation':raise RuntimeError('cylinder orientation outside validated geometry')
    cycle.check_stabilization_collision=collision
    def pose():return S(position=S(x=.0006 if case=='move' else 0.,y=0.,z=.05))
    cycle.check_pose_feed=lambda:(clock.now,pose())
    cycle.joints=lambda s:(np.zeros(5),np.zeros(6))
    def feedback():
        error=.02 if case=='persistent' or (case=='transient' and clock.now<.4) else .001
        return {'gripper_stamp':clock.now-(2. if case=='stale' else 0.),'gripper_names':w.p.GRIPPER,
                'gripper_positions':[error]*6}
    cycle.feedback=S(snapshot=feedback)
    cycle.gap=lambda *args:.020 + (.0001 if case=='unstable' and int(clock.now*10)%2 else 0.)
    def spin(node,timeout_sec):clock.now+=max(timeout_sec,.000001)
    progress={};failure=None
    with patch.object(w,'time',clock),patch.object(w.rclpy,'spin_once',spin):
        try:cycle.closure_endpoint(np.zeros(6),np.array([1.,0.,0.]),progress)
        except RuntimeError as error:failure=str(error)
    if case in ('pass','transient'):
        assert failure is None and progress['success'] and clock.now>=.5
    else:assert failure is not None,(case,progress)
    print(name,'PASS',failure or f'settled in {clock.now:.3f} simulated seconds')

for item in ('pass','transient','persistent','unstable','move','stale','collision','orientation'):
    run(item,item)

# Exercise the actual geometry gate and collision permissions independently.
import math
pose=S(position=S(x=.1,y=.2,z=.05),orientation=S(x=0.,y=0.,z=0.,w=1.))
scene=S(world=S(collision_objects=[S(id=w.CYLINDER_ID,pose=None)]),robot_state=S())
cycle=w.OneCycle.__new__(w.OneCycle);cycle.preview=S(model=None)
cycle.cylinder_id=w.CYLINDER_ID
allowed=[];seen=[]
checker=S(local=S(allowed_collision_matrix=S(set_entry=lambda a,b,c:allowed.append((a,b,c)))))
class Checker:
    local=checker.local
    def __call__(self,state):seen.append(state)
with patch.object(w.p,'local_scene',lambda s,m:s), patch.object(w.drop,'ContactCheck',lambda s:Checker()), \
     patch.object(w.p,'state_at',lambda *args:args):
    cycle.check_stabilization_collision(scene,np.zeros(5),np.zeros(6),pose)
    assert len(seen)==1 and {x[0] for x in allowed}=={'finger_1','finger_2'}
    pose.orientation.x=math.sin(.01/2);pose.orientation.w=math.cos(.01/2)
    try:cycle.check_stabilization_collision(scene,np.zeros(5),np.zeros(6),pose)
    except RuntimeError as exc:assert 'orientation' in str(exc)
    else:raise AssertionError('Tilted cylinder accepted')
print('actual orientation gate and intended finger permissions: PASS')
