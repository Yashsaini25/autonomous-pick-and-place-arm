"""Fail-closed runner-side link to an independent production guard."""
import json,os,time
from pathlib import Path
from emergency_stop import process_identity
from command_interlock import CommandInterlock
class GuardClient:
 def __init__(self,directory,pid,start_tick,max_age=1.,watchdog=None):
  self.path=Path(directory);self.pid=int(pid);self.tick=int(start_tick);self.max_age=max_age;self.watchdog=watchdog;self.interlock=CommandInterlock(directory)
 def check(self):
  if (self.path/'emergency_latch.json').exists() or (self.path/'fault_pending').exists() or (self.path/'watchdog_latch.json').exists():raise RuntimeError('Actuator safety fault is latched or pending')
  if self.watchdog is not None:
   parent=process_identity(self.watchdog[0])
   if not parent or parent['start_tick']!=self.watchdog[1] or parent['state']=='Z':raise RuntimeError('Actuator guard watchdog is not alive')
  process=process_identity(self.pid)
  if not process or process['start_tick']!=self.tick or process['state']=='Z':raise RuntimeError('Actuator guard process is not alive')
  try:data=json.loads((self.path/'guard_heartbeat.json').read_text())
  except (OSError,ValueError) as error:raise RuntimeError('Actuator guard heartbeat unavailable') from error
  if data.get('pid')!=self.pid or time.monotonic()-data.get('wall_monotonic_s',0)>self.max_age:raise RuntimeError('Actuator guard heartbeat stale')

 def require_motion_admission(self):
  if (self.path/'stationary-clock-study').exists():
   raise RuntimeError('Controller clock study permits stationary planning only')

 def submit(self,node,client,goal,callback):
  """Serialize admission until goal acknowledgement; faults pause independently."""
  import rclpy
  with self.interlock.locked(timeout=6.):
   self.check()
   self.require_motion_admission()
   sent=client.send_goal_async(goal,feedback_callback=callback)
   rclpy.spin_until_future_complete(node,sent,timeout_sec=5.)
   if not sent.done() or sent.result() is None:raise RuntimeError('Guarded goal acknowledgement unknown')
   return sent


def attach_active(root,profile):
 """Attach only to the watchdog registered for the current simulator session."""
 manifests=list((Path(root)/'logs/sim-processes').glob('*.tsv'))
 if len(manifests)!=1:raise RuntimeError('Expected one active simulator manifest')
 manifest=manifests[0];rows=[line.split('\t') for line in manifest.read_text().splitlines()]
 watchdog=[row for row in rows if len(row)==3 and row[0]=='actuator-watchdog']
 if len(watchdog)!=1:raise RuntimeError('Calibrated actuator watchdog is not registered')
 pointer=manifest.with_suffix('.guard');directory=Path(pointer.read_text().strip())
 permitted=(Path(root)/'logs/actuator-guard').resolve()
 if permitted not in directory.resolve().parents:raise RuntimeError('Unexpected actuator guard directory')
 ready=json.loads((directory/'guard_ready.json').read_text())
 if ready.get('profile')!=profile:raise RuntimeError('Guard profile does not match verified runtime')
 identity=process_identity(int(ready['pid']))
 if not identity:raise RuntimeError('Guard process missing')
 client=GuardClient(directory,int(ready['pid']),identity['start_tick'],watchdog=(int(watchdog[0][1]),int(watchdog[0][2])))
 client.check();return client
