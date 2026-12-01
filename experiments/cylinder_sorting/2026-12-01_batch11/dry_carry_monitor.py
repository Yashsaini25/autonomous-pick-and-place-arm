"""Check the live carry attachment guard without robot commands."""
import json
from pathlib import Path
import threading
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
import one_cycle as w

def run(displacement):
    cycle=w.OneCycle.__new__(w.OneCycle)
    cycle.trace=S(lock=threading.Lock(),samples=[(0.,S(position=S(x=displacement,y=0.,z=0.)))],
                  latest_wall=5.,fixture_poses={})
    cycle.fixed={};cycle.feedback_error=None;cycle.arm_latest=(5.,np.zeros(5))
    cycle.carry_watch=(np.eye(4),np.zeros(6));cycle.record={}
    cycle.preview=S(kin=S(transforms=lambda v:{w.c.held.TOOL_LINK:np.eye(4)}))
    failure=None
    with patch.object(w,'available_memory',lambda:None),patch.object(w,'time',S(monotonic=lambda:5.)):
        try:cycle.check_pose_feed()
        except RuntimeError as error:failure=str(error)
    assert (failure is None) == (displacement<=.004)
    return {'displacement_mm':1000*displacement,'failure':failure,
            'recorded_max_mm':cycle.record['maximum_carry_attachment_error_mm']}

if __name__=='__main__':
    result=[run(.0039),run(.0041)]
    Path(__file__).with_name('dry_carry_monitor.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
