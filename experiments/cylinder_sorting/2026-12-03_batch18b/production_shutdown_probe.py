"""Test-only unconfirmed-pause injection against an actual managed stack."""
import json,sys,time
from pathlib import Path
from emergency_stop import FaultLatch
from managed_shutdown import shutdown_manifest
class NoConfirmation:
 def request(self,timeout):return {'injected':True}
 def confirm(self,after,timeout):return {'verified':False,'injected':True}
events=[];f=FaultLatch(NoConfirmation(),lambda:{'injected':True},lambda:shutdown_manifest(sys.argv[1]),events.append)
f.trigger('test-only unconfirmed physics pause')
if not f.done.wait(20):raise RuntimeError('Shutdown fallback timed out')
Path(sys.argv[2]).write_text(json.dumps({'events':events,'result':f.result},indent=2)+'\n');print(json.dumps(f.result))
if not f.result.get('shutdown',{}).get('terminated'):raise RuntimeError('Production groups not all verified stopped')
