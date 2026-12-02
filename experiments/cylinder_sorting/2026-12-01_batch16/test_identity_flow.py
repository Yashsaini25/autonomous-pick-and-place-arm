"""Check live pose subscription selects only the explicitly assigned instance."""
from collections import deque
from types import SimpleNamespace as S
import threading
import one_cycle as w
trace=w.PoseTrace.__new__(w.PoseTrace);trace.cylinder_id='sorting_cylinder_20261129_006_x'
trace.samples=deque(maxlen=3);trace.fixtures={'fixture'};trace.fixture_poses={};trace.latest_wall=0.;trace.lock=threading.Lock()
from gz.msgs.pose_v_pb2 import Pose_V
msg=Pose_V();msg.header.stamp.sec=2
for name in ('sorting_cylinder',trace.cylinder_id,'fixture'):
    msg.pose.add().name=name
trace.observe(msg)
assert len(trace.samples)==1 and trace.samples[0][1].name==trace.cylinder_id
assert 'fixture' in trace.fixture_poses
print('explicit pose identity: PASS')
