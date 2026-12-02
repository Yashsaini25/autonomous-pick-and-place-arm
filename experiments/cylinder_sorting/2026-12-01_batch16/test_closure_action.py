"""Exercise changed closure callback and controller-result handling with mocks."""
from types import SimpleNamespace as S
import time
from unittest.mock import patch
import numpy as np
import one_cycle as w

class Future:
    def __init__(self,v):self.v=v
    def done(self):return True
    def result(self):return self.v
class Client:
    error=.014545;status=w.GoalStatus.STATUS_SUCCEEDED;collision=False
    def __init__(self,*a):pass
    def wait_for_server(self,timeout_sec):return True
    def send_goal_async(self,goal,feedback_callback):
        names=goal.trajectory.joint_names;values=[.01]*len(names)
        feedback_callback(S(feedback=S(joint_names=names,error=S(positions=[self.error]*len(names)),
                                      actual=S(positions=values),desired=S(positions=values))))
        return Future(S(accepted=True,get_result_async=lambda:Future(
            S(status=self.status,result=S(error_code=0)))))
    def destroy(self):pass

def case(name,error,status,expected,unexpected_collision=False):
    Client.error=error;Client.status=status
    wrapper=w.OneCycle.__new__(w.OneCycle);scene=S(robot_state=None)
    wrapper.cylinder_id=w.CYLINDER_ID
    wrapper.node=S(scene=lambda:scene);wrapper.phase='test';wrapper.executing=False
    wrapper.record={'stages':[],'tracking_trips':[]};wrapper.save=lambda:None
    wrapper.event=lambda event:None
    wrapper.arm_hold=None;wrapper.feedback_error=None;wrapper.arm_latest=(w.time.monotonic(),np.zeros(5))
    wrapper.held_xy_guard=None;wrapper.held_gripper_target=None
    pose=S(position=S(x=0.,y=0.,z=.05),orientation=S(x=0.,y=0.,z=0.,w=1.))
    wrapper.models={w.CYLINDER_ID:pose};wrapper.arm_latest=(time.monotonic(),np.zeros(5))
    def observed(*a):
        if wrapper.feedback_error:raise RuntimeError(wrapper.feedback_error)
        return 1.,pose
    wrapper.check_pose_feed=observed
    wrapper.joints=lambda s:(np.zeros(5),np.zeros(6));wrapper.gap=lambda *a:.02268
    wrapper.preview=S(geometry=S(gaps=lambda *a:(.0001,.0001)),kin=S(fk=lambda q:(np.zeros(3),)))
    wrapper.closure_endpoint=lambda target,axis,progress:scene
    path=w.p.timed_path([np.zeros(6),np.full(6,.1)],w.p.GRIPPER,4.)
    calls=[0]
    def collision(state):
        calls[0]+=1
        if unexpected_collision and calls[0]>7:raise RuntimeError('unexpected collision')
    with patch.object(w,'ActionClient',Client),patch.object(w.rclpy,'spin_until_future_complete',lambda *a,**k:None),\
         patch.object(w.p,'state_at',lambda *a,**k:S()),patch.object(w.p,'replay',lambda *a,**k:None):
        failure=None
        try:wrapper.execute('closure',path,scene,collision=collision,closing_axis=np.ones(3))
        except RuntimeError as exc:failure=str(exc)
    if expected is None:assert failure is None,(name,failure)
    else:assert failure and expected in failure,(name,failure)
    print(name,'PASS',failure or 'accepted post-switch transient')

case('batch15 transient',.014545,w.GoalStatus.STATUS_SUCCEEDED,None)
case('excessive error',.061,w.GoalStatus.STATUS_SUCCEEDED,'0.06')
case('controller failure',.001,w.GoalStatus.STATUS_ABORTED,'controller error')
case('unexpected collision',.001,w.GoalStatus.STATUS_SUCCEEDED,'collision',True)
