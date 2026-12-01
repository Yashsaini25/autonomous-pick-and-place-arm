"""Check that an active controller goal is canceled and stationary state verified."""
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
import one_cycle as w

class Future:
    def __init__(self,value=None,done=True):self.value=value;self.complete=done
    def done(self):return self.complete
    def result(self):return self.value
class Client:
    instance=None
    def __init__(self,*args):Client.instance=self;self.canceled=False;self.result_future=Future(done=False)
    def wait_for_server(self,timeout_sec):return True
    def send_goal_async(self,goal,feedback_callback):
        def cancel():
            self.canceled=True;self.result_future.complete=True
            return Future(S(goals_canceling=[1]))
        return Future(S(accepted=True,get_result_async=lambda:self.result_future,cancel_goal_async=cancel))
    def destroy(self):pass
cycle=w.OneCycle.__new__(w.OneCycle);cycle.node=S(scene=lambda:S(robot_state=None))
cycle.phase='test';cycle.executing=False;cycle.record={'stages':[],'tracking_trips':[]}
cycle.save=lambda:None;cycle.event=lambda event:None;cycle.arm_hold=None;cycle.feedback_error=None
cycle.held_xy_guard=None;cycle.held_gripper_target=None
cycle.joints=lambda scene:(np.zeros(5),np.zeros(6))
pose=S(position=S(x=0.,y=0.,z=.05),orientation=S(x=0.,y=0.,z=0.,w=1.))
calls=[0];stationary=[]
def check(*a):
    calls[0]+=1
    if calls[0]>=4:raise RuntimeError('Available memory is below 1 GiB')
    return 1.,pose
cycle.check_pose_feed=check;cycle.wait_cancel_stationary=lambda:stationary.append(True)
path=w.p.timed_path([np.zeros(6),np.full(6,.1)],w.p.GRIPPER,4.)
with patch.object(w,'ActionClient',Client),patch.object(w.rclpy,'spin_until_future_complete',lambda *a,**k:None), \
     patch.object(w.rclpy,'spin_once',lambda *a,**k:None),patch.object(w.p,'replay',lambda *a,**k:None), \
     patch.object(w.p,'state_at',lambda *a,**k:S()):
    try:cycle.execute('opening',path,S(robot_state=None),collision=lambda s:None)
    except RuntimeError as exc:assert 'memory' in str(exc).lower(),str(exc)
    else:raise AssertionError('memory stop did not abort the goal')
assert Client.instance.canceled and stationary and cycle.record['stages'][0]['cancel_confirmed']
print('active goal canceled and stationary check invoked on memory stop: PASS')
