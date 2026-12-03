"""Test-only forced pause failure: stop only the given verified isolated group."""
import json,sys,time
from pathlib import Path
from emergency_stop import FaultLatch,process_identity,shutdown_group
pid=int(sys.argv[1]);ident=process_identity(pid)
if not ident or ident['pgrp']!=pid:raise RuntimeError('Test group identity mismatch')
class UnconfirmedPause:
 def request(self,timeout):return {'test_injected_unconfirmed':True}
 def confirm(self,after,timeout):return {'verified':False,'test_injected':True}
events=[];f=FaultLatch(UnconfirmedPause(),lambda:{'test_only':True},lambda:shutdown_group(pid,ident['start_tick'],timeout=12.),events.append)
f.trigger('test-only unconfirmed pause')
if not f.done.wait(16):raise RuntimeError('Shutdown deadline exceeded')
result={'events':events,'result':f.result}
Path(sys.argv[2]).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
if not f.result.get('shutdown',{}).get('terminated'):raise RuntimeError('Managed group was not verified terminated')
