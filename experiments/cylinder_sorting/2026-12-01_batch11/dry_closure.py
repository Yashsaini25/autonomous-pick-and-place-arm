"""Exercise closure contact endpoint checks without sending controller goals."""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
import one_cycle as w

class Clock:
    def __init__(self): self.now=0.
    def monotonic(self): return self.now

def test(name, error=0.0021, displacement=0., gap=.020, expect_pass=True):
    clock=Clock(); target=np.zeros(6);arm=np.zeros(5)
    base=S(position=S(x=0.,y=0.,z=.05));pose=S(position=S(x=displacement,y=0.,z=.05))
    cycle=w.OneCycle.__new__(w.OneCycle)
    cycle.models={w.CYLINDER_ID:base};cycle.node=S(scene=lambda:S())
    cycle.joints=lambda scene:(arm,np.array([0.,error,0.,0.,0.,0.]))
    cycle.gap=lambda a,g,axis:gap
    cycle.check_pose_feed=lambda *a,**k:(clock.now,pose)
    cycle.arm_hold=None;cycle.record={'stages':[]};saved=[]
    cycle.save=lambda:saved.append(deepcopy(cycle.record))
    def spin(node,timeout_sec=.02):clock.now+=timeout_sec
    progress={};cycle.record['stages'].append(progress)
    failed=None
    with patch.object(w,'time',clock),patch.object(w.rclpy,'spin_once',spin):
        try:cycle.closure_endpoint(target,np.array([1.,0.,0.]),progress)
        except RuntimeError as e:failed=str(e)
    assert bool(failed) != expect_pass
    assert progress['endpoint_errors_rad'] and progress['closure_samples']
    assert saved[-1]['stages'][0]['endpoint_errors_rad']==progress['endpoint_errors_rad']
    if expect_pass:
        assert progress['closure_settling_time_s']>=.5 and progress['success']
    return {'case':name,'failure':failed,'samples':len(progress['closure_samples']),
            'errors_rad':progress['endpoint_errors_rad'],'gap_mm':1000*gap}

if __name__=='__main__':
    cases=[test('contact_error_over_0.002_allowed'),test('joint_error_over_0.01',error=.0101,expect_pass=False),
           test('cylinder_xy_at_limit',displacement=.0005,expect_pass=False),
           test('gap_outside_range',gap=.021,expect_pass=False)]
    Path(__file__).with_name('dry_closure.json').write_text(json.dumps(cases,indent=2)+'\n')
    print(json.dumps(cases,indent=2))
