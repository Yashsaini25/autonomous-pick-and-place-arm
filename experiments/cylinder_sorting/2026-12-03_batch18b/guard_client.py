"""Fail-closed runner-side link to an independent production guard."""
import json,os,time
from pathlib import Path
from emergency_stop import process_identity
class GuardClient:
 def __init__(self,directory,pid,start_tick,max_age=1.):
  self.path=Path(directory);self.pid=int(pid);self.tick=int(start_tick);self.max_age=max_age
 def check(self):
  if (self.path/'emergency_latch.json').exists():raise RuntimeError('Actuator safety fault is latched')
  process=process_identity(self.pid)
  if not process or process['start_tick']!=self.tick or process['state']=='Z':raise RuntimeError('Actuator guard process is not alive')
  try:data=json.loads((self.path/'guard_heartbeat.json').read_text())
  except (OSError,ValueError) as error:raise RuntimeError('Actuator guard heartbeat unavailable') from error
  if data.get('pid')!=self.pid or time.monotonic()-data.get('wall_monotonic_s',0)>self.max_age:raise RuntimeError('Actuator guard heartbeat stale')
