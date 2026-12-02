"""Stationary read-only comparison; graph presence is not an absence proof."""
import json,time
from pathlib import Path
from gz.transport import Node
from gz.msgs.empty_pb2 import Empty
from gz.msgs.scene_pb2 import Scene
from gz.msgs.stringmsg_pb2 import StringMsg
import sys
sys.path[:0]=[str(Path(__file__).resolve().parents[3]/"scripts"),str(Path(__file__).resolve().parents[3]/"experiments/yaw_sweep")]
from restore_scene import read_poses
from restore_cylinder_scene import available_memory
HERE=Path(__file__).parent

def main():
 identity=json.loads((HERE/'progress.json').read_text())['current_identity'];node=Node();rows=[]
 for i in range(3):
  available_memory();entry={'iteration':i,'identity':identity,'wall_unix_s':time.time()}
  for name,typ in [('info',Scene),('graph',StringMsg)]:
   start=time.monotonic()
   try:
    ok,result=node.request('/world/empty/scene/'+name,Empty(),Empty,typ,4000)
    entry[name]={'ok':bool(ok),'seconds':time.monotonic()-start}
    if ok:entry[name]['identity_present']=(any(m.name==identity for m in result.model) if name=='info' else identity in result.data)
   except Exception as error:entry[name]={'error':str(error),'seconds':time.monotonic()-start}
  start=time.monotonic()
  try:entry['pose']={'present':identity in read_poses(node,{identity},settle_seconds=1.),'seconds':time.monotonic()-start}
  except Exception as error:entry['pose']={'error':str(error),'seconds':time.monotonic()-start}
  rows.append(entry)
 (HERE/'transport_probe.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(rows,indent=2),flush=True)
if __name__=='__main__':main()
