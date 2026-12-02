"""Mock aggregate guard comparison, recovery classification and incremental records."""
import csv,json,tempfile,time
import numpy as np
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import batch_runner as b
from gripper_guards import check

previous=json.loads((Path(__file__).parent.parent/'2026-12-01_batch15/qualifying_cycle.json').read_text())
closure=next(s for s in previous['stages'] if s['stage']=='closure')
assert closure['peak_rad']<.06 and closure['switch']['gap_mm']<23.
check([.014545],[.1],[0.],contact=False)
successful=json.loads((Path(__file__).parent.parent/'2026-12-01_batch12/resumed_cycle.json').read_text())
settled=next(s for s in successful['stages'] if s['stage']=='resumed closure verification')
assert max(map(abs,settled['endpoint_errors_rad']))<.01 and settled['success']
assert b.classify(RuntimeError('Grasp did not stabilize within 2 s simulation time.'))=='FAILED'
assert b.classify(RuntimeError('controller error while moving')) is None
assert b.classify(RuntimeError('Unexpected collision')) is None
assert b.classify(RuntimeError('Stationary arm feedback remained stale for 10 s.'))=='ABORTED'
assert b.classify(RuntimeError('Arm exceeded 0.02 rad')) is None
assert b.classify(RuntimeError('gripper stall')) is None
assert b.sustained_growth([219.,241.,254.,266.])
assert not b.sustained_growth([219.,241.,244.,246.])

with tempfile.TemporaryDirectory() as tmp:
    b.CSV=Path(tmp)/'trials.csv';b.SUMMARY=Path(tmp)/'summary.json';b.PROGRESS=Path(tmp)/'progress.json'
    for i,outcome in enumerate(('SUCCESS','FAILED','ABORTED'),1):
        row={k:'' for k in b.FIELDS};row.update(trial=i,outcome=outcome,color='red')
        b.record(row);summary=json.loads(b.SUMMARY.read_text())
        assert summary['completed']==i and len(list(csv.DictReader(b.CSV.open())))==i
    assert summary['physical_determinate']==2 and summary['physical_success_rate']==.5
    try:b.record(row)
    except RuntimeError as exc:assert 'already recorded' in str(exc)
    else:raise AssertionError('Duplicate trial was accepted')
    b.atomic(b.PROGRESS,{'next_sample':4,'in_progress':None,'automatic_recoveries':2})
    assert json.loads(b.PROGRESS.read_text())['automatic_recoveries']==2
    b.reserve_recovery()
    assert json.loads(b.PROGRESS.read_text())['automatic_recoveries']==3
    for _ in range(8):b.reserve_recovery()
    try:b.reserve_recovery()
    except RuntimeError as exc:assert 'Eleven automatic recoveries' in str(exc)
    else:raise AssertionError('Twelfth recovery must be refused')
    assert json.loads(b.PROGRESS.read_text())['automatic_recoveries']==11
    assert b.classify(RuntimeError('Pickup planning exhausted three attempts: private collision check failed'))=='ABORTED'
    assert b.classify(b.w.PreMotionPathRejected('collision'))=='ABORTED'
    b.enforce_recovery_limit_at_boundary({'automatic_recoveries':10})
    try:b.enforce_recovery_limit_at_boundary({'automatic_recoveries':11})
    except RuntimeError as exc:assert 'holding before next sample' in str(exc)
    else:raise AssertionError('Exhausted recovery budget must stop at boundary')

events=[];now=time.monotonic()
snap={'arm_stamp':now,'joint_stamp':now,'gripper_stamp':now,'joint_velocity':[0.]*5,
      'command_velocity':[0.]*5,'measured_velocity':[0.]*5}
class FakeCycle:
    cylinder_id=b.w.CYLINDER_ID
    feedback=S(snapshot=lambda:snap)
    node=S();preview=S(model=None);feedback_error=None;held_gripper_target=None
    phase='';next_pick=S()
    def check_pose_feed(self):events.append('fixtures')
    def cylinder_pose(self):return S()
    def sync(self,p):events.append('sync');return S(robot_state=S())
    def joints(self,s):return np.zeros(5),np.full(6,.1)
    def execute(self,*a,**k):events.append('open');return S()
    def grip_path(self,*a):return S()
    def staged_return(self,*a):events.append('return')
    def respawn_next(self):events.append('reset')
checker=S(local=S(allowed_collision_matrix=S(set_entry=lambda *a:None)))
with patch.object(b.w,'controller_states',lambda n:{k:'active' for k in b.w.CONTROLLERS}),\
     patch.object(b.w.p,'local_scene',lambda *a:None),patch.object(b.w.drop,'ContactCheck',lambda *a:checker):
    b.recover(FakeCycle())
assert events==['fixtures','sync','open','sync','return','reset'],events
print('aggregate comparison (no trace replay), phase guards, recovery ordering and incremental progress: PASS')
