"""Check held-cylinder XY boundary without sending a goal."""
import json
from pathlib import Path
import threading
from types import SimpleNamespace as S
from unittest.mock import patch
import one_cycle as w

def run(dx,dz):
    obj=w.OneCycle.__new__(w.OneCycle)
    pose=S(position=S(x=dx,y=0.,z=dz))
    obj.trace=S(lock=threading.Lock(),samples=[(0.,pose)],latest_wall=1.,fixture_poses={})
    obj.fixed={};obj.feedback_error=None;obj.carry_watch=None;obj.held_xy_guard=(0.,0.,0.);obj.record={}
    failure=None
    with patch.object(w,'available_memory',lambda:None),patch.object(w,'time',S(monotonic=lambda:1.)):
        try:obj.check_pose_feed()
        except RuntimeError as error:failure=str(error)
    assert (failure is None)==(abs(dx)<=.0005)
    return {'dx_mm':1000*dx,'dz_mm':1000*dz,'failure':failure}
if __name__=='__main__':
    result=[run(.00049,.005),run(.00051,0.)]
    Path(__file__).with_name('dry_held_guard.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
