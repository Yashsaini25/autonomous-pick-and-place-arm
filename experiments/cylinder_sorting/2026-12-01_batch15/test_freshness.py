"""Mock stale, delayed, stationary and moving feedback decisions."""
import json
from pathlib import Path
import freshness

class Clock:
    def __init__(self):self.t=100.
    def now(self):return self.t
    def sleep(self,s):self.t+=s

def case(name,moving,refresh_after=None,velocity=0.,expect_error=False):
    clock=Clock();events=[]
    def snapshot():
        age=.05 if refresh_after is not None and clock.t>=100.+refresh_after else 2.
        return {'arm_stamp':clock.t-age,'joint_stamp':clock.t-.02,
                'joint_velocity':[velocity]*5,'command_velocity':[0.]*5,'measured_velocity':[0.]*5}
    result=error=None
    try:result=freshness.ensure_arm(snapshot,moving,'mock '+name,events.append,clock.now,clock.sleep)
    except RuntimeError as exc:error=str(exc)
    assert bool(error)==expect_error,(name,error)
    if events:
        assert all('age_s' in e and 'phase' in e and 'cpu_run_queue' in e for e in events)
    if moving and events:assert clock.t==100.
    return {'case':name,'result':result,'error':error,'stale_records':len(events),'simulated_wait_s':clock.t-100.}

if __name__=='__main__':
    cases=[case('fresh_stationary',False,0.),case('delayed_stationary',False,.4),
           case('timeout_stationary',False,None,expect_error=True),
           case('stale_moving',True,None,expect_error=True),
           case('unknown_motion',False,None,.01,True)]
    Path(__file__).with_name('test_freshness.json').write_text(json.dumps(cases,indent=2)+'\n')
    print(json.dumps(cases,indent=2))
