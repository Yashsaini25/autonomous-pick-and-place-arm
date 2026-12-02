"""Check live pose subscription selects only the explicitly assigned instance."""
from collections import deque
from types import SimpleNamespace as S
import threading
import one_cycle as w
trace=w.PoseTrace.__new__(w.PoseTrace);trace.cylinder_id='sorting_cylinder_20261129_006_x'
trace.samples=deque(maxlen=3);trace.fixtures={'fixture'};trace.fixture_poses={};trace.latest_wall=0.;trace.lock=threading.Lock()
msg=S(header=S(stamp=S(sec=2,nanosec=0)),pose=[S(name='sorting_cylinder'),S(name=trace.cylinder_id),S(name='fixture')])
trace.observe(msg)
assert len(trace.samples)==1 and trace.samples[0][1].name==trace.cylinder_id
assert 'fixture' in trace.fixture_poses
cycle=w.OneCycle.__new__(w.OneCycle);cycle.cylinder_id=trace.cylinder_id
try:cycle.respawn_next()
except RuntimeError as e:assert 'not yet integrated' in str(e)
else:raise AssertionError('unfinished reset did not fail closed')
print('explicit pose identity and unfinished reset fail-closed: PASS')
