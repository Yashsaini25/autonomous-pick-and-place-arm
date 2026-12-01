"""Ensure low memory cancels an outstanding plan and cannot return its path."""
from types import SimpleNamespace as S
from unittest.mock import patch
import one_cycle as w

class Future:
    def __init__(self, result=None, done=True):self.value=result;self.complete=done
    def done(self):return self.complete
    def result(self):return self.value
class Client:
    instance=None
    def __init__(self,*args):self.cancelled=False;Client.instance=self
    def wait_for_server(self,timeout_sec):return True
    def send_goal_async(self,goal):
        self.result_future=Future(None,False)
        def cancel():
            self.cancelled=True;self.result_future.complete=True
            return Future(S(goals_canceling=[1]))
        return Future(S(accepted=True,get_result_async=lambda:self.result_future,cancel_goal_async=cancel))
    def destroy(self):pass
class Watch:
    def __init__(self):self.checks=0
    def check(self):
        self.checks+=1
        if self.checks>=2:raise RuntimeError('memory is below stop')
node=S(private_world=[],memory_watch=Watch())
goal=S(request=S(),planning_options=S(plan_only=True,planning_scene_diff=S(world=S(collision_objects=[]))))
with patch.object(w,'ActionClient',Client),patch.object(w.rclpy,'spin_until_future_complete',lambda *a,**k:None):
    try:w.PlanNode.action(node,w.c.MoveGroup,'/move_action',goal)
    except RuntimeError as exc:assert 'memory is below' in str(exc)
    else:raise AssertionError('low memory did not stop planning')
    assert Client.instance.cancelled
print('low memory cancels outstanding plan without returning a trajectory: PASS')
node.memory_watch=None
with patch.object(w,'ActionClient',Client),patch.object(w.rclpy,'spin_until_future_complete',lambda *a,**k:None):
    try:w.PlanNode.action(node,w.c.MoveGroup,'/move_action',goal,timeout=0.)
    except RuntimeError as exc:assert 'timed out' in str(exc)
    else:raise AssertionError('Planning timeout returned a trajectory')
    assert Client.instance.cancelled
print('planning timeout cancels outstanding goal: PASS')
