"""Exercise the real wrapper's settling paths with fake controller feedback."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import json
import numpy as np
import one_cycle as w

class Clock:
    def __init__(self): self.now=0.
    def monotonic(self): return self.now

class Future:
    def __init__(self,value): self.value=value
    def done(self): return True
    def result(self): return self.value

class Client:
    def __init__(self,*args): pass
    def wait_for_server(self,timeout_sec): return True
    def send_goal_async(self,goal,feedback_callback):
        names=goal.trajectory.joint_names
        feedback_callback(S(feedback=S(joint_names=names,error=S(positions=[0.]*len(names)),
                                     actual=S(positions=goal.trajectory.points[-1].positions))))
        return Future(S(accepted=True,get_result_async=lambda:Future(
            S(status=w.GoalStatus.STATUS_SUCCEEDED,result=S(error_code=0)))))
    def destroy(self): pass

def run_case(name, settle, reject=False):
    clock=Clock(); target=np.array([.1,.2,.3,.1,.1]); start=np.zeros(5)
    scene=S(robot_state=object())
    wrapper=w.OneCycle.__new__(w.OneCycle)
    wrapper.node=S(scene=lambda:scene)
    wrapper.preview=S(kin=S(fk=lambda q:(np.asarray(q[:3]),)))
    wrapper.record={'stages':[],'tracking_trips':[]};wrapper.arm_hold=None
    wrapper.feedback_error=None;wrapper.arm_latest=(0.,start)
    wrapper.check_pose_feed=lambda seated=False:(0,S())
    wrapper.joints=lambda s:(start,np.zeros(6))
    saved=[];wrapper.save=lambda:saved.append(deepcopy(wrapper.record))
    def spin(node,timeout_sec=.02):
        clock.now+=timeout_sec
        offset=.003 if (not settle or clock.now < .4) else .0005
        wrapper.arm_latest=(clock.now,target+np.array([offset,0,0,0,0]))
    path=w.p.timed_path([start,target],w.p.ARM,4.)
    def replay(path,inspect,*args):
        if reject:
            raise RuntimeError('synthetic validation failure')
        if inspect is not None:
            for p in path.points: inspect(np.array(p.positions))
    with patch.object(w,'ActionClient',Client), patch.object(w,'time',clock), \
         patch.object(w.rclpy,'spin_once',spin), patch.object(w.rclpy,'spin_until_future_complete',lambda *a,**k:None), \
         patch.object(w.p,'state_at',lambda *a,**k:object()), patch.object(w.p,'replay',replay):
        failure=None
        try: wrapper.execute(name,path,scene,collision=lambda _:None,free=True)
        except RuntimeError as e: failure=str(e)
    stage=wrapper.record['stages'][0]
    assert np.allclose(stage['endpoint_target_rad'],target,atol=1e-12)
    if reject:
        assert failure == 'synthetic validation failure' and stage['endpoint_errors_rad']
        assert stage['validation_failure'] == failure and stage['endpoint_tool_error_mm'] is not None
        assert saved[-1]['stages'][0]['endpoint_errors_rad'] == stage['endpoint_errors_rad']
        return {'case':name,'failure':failure,'endpoint_errors_rad':stage['endpoint_errors_rad'],
                'tool_error_mm':stage['endpoint_tool_error_mm']}
    assert stage['endpoint_errors_rad'] and stage['endpoint_samples'] and stage['endpoint_tool_error_mm'] is not None
    if settle:
        assert failure is None and stage['success'] and stage['settling_time_s'] >= .5
    else:
        assert failure and '0.002 rad endpoint' in failure and stage['settling_time_s'] >= 5.
        assert not stage.get('success',False)
    assert saved[-1]['stages'][0]['endpoint_errors_rad']==stage['endpoint_errors_rad']
    return {'case':name,'failure':failure,'settling_time_s':stage['settling_time_s'],
            'sample_count':len(stage['endpoint_samples']),'endpoint_errors_rad':stage['endpoint_errors_rad'],
            'tool_error_mm':stage['endpoint_tool_error_mm']}

def opening_case(settle):
    clock=Clock();scene=S(robot_state=object());arm=np.zeros(5);start=np.full(6,.3);target=np.zeros(6)
    wrapper=w.OneCycle.__new__(w.OneCycle);wrapper.node=S(scene=lambda:scene)
    wrapper.preview=S(kin=S(fk=lambda q:(np.asarray(q[:3]),)))
    wrapper.record={'stages':[],'tracking_trips':[]};wrapper.arm_hold=None
    wrapper.feedback_error=None;wrapper.arm_latest=(0.,arm)
    wrapper.check_pose_feed=lambda seated=False:(0,S())
    wrapper.joints=lambda s:(arm,start if clock.now==0 else np.full(6,.0005 if settle and clock.now>=.4 else .003))
    wrapper.save=lambda:None
    def spin(node,timeout_sec=.02):clock.now+=timeout_sec;wrapper.arm_latest=(clock.now,arm)
    path=w.p.timed_path([start,target],w.p.GRIPPER,4.)
    with patch.object(w,'ActionClient',Client),patch.object(w,'time',clock), \
         patch.object(w.rclpy,'spin_once',spin),patch.object(w.rclpy,'spin_until_future_complete',lambda *a,**k:None), \
         patch.object(w.p,'state_at',lambda *a,**k:object()),patch.object(w.p,'replay',lambda *a,**k:None):
        failure=None
        try:wrapper.execute('mock opening',path,scene,collision=lambda _:None)
        except RuntimeError as exc:failure=str(exc)
    result=wrapper.record['stages'][0]
    if settle:assert failure is None and result['settling_time_s']>=.5
    else:assert failure and '0.002 rad endpoint' in failure and result['settling_time_s']>=5.
    return {'case':'opening settle' if settle else 'opening timeout','failure':failure,
            'settling_time_s':result['settling_time_s'],'samples':len(result['endpoint_samples'])}

if __name__=='__main__':
    results=[run_case('delayed_settle',True),run_case('settling_timeout',False),
             run_case('validation_rejection',False,True),opening_case(True),opening_case(False)]
    Path(__file__).with_name('dry_settling.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(results,indent=2))
