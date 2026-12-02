"""Read-only live callback check for the current unique cylinder."""
import json,time
from pathlib import Path
from gz.transport import Node
import one_cycle as w
p=Path(__file__).parent
state=json.loads((p/'progress.json').read_text());name=state['current_identity']
trace=w.PoseTrace(Node(),[s.name for s in w.objects(w.load()) if not s.cylinder],cylinder_id=name)
try:
 time.sleep(3.)
 with trace.lock:
  samples=list(trace.samples);fixtures=sorted(trace.fixture_poses);age=time.monotonic()-trace.latest_wall
 w.require(len(samples)>=5 and age<1.,'Unique cylinder feedback remains stale')
 w.require(len(fixtures)==4,'Fixture feedback missing')
 result={'identity':name,'samples':len(samples),'age_s':age,'first_sim_s':samples[0][0],
         'last_sim_s':samples[-1][0],'fixtures':fixtures}
 (p/'unique_pose_live.json').write_text(json.dumps(result,indent=2)+'\n')
 print(json.dumps(result,indent=2))
finally:trace.close()
