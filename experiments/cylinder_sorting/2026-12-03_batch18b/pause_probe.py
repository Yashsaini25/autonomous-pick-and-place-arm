"""Independent test pause; no unpause and no robot motion."""
import json,sys,time
from pathlib import Path
from gz.transport import Node
from emergency_stop import PauseVerifier,discover_world
node=Node();world=discover_world(node);v=PauseVerifier(node,world)
time.sleep(.5);before=time.monotonic();reply=v.request(timeout=1.);verified=v.confirm(before,timeout=4.)
result={'world':world,'service':'/world/'+world+'/control','reply':reply,'confirmation':verified}
Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n');v.close();print(json.dumps(result));sys.exit(0 if verified['verified'] else 1)
