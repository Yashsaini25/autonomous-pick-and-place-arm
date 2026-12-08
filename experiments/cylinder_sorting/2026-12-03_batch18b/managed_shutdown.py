"""Emergency shutdown of the registered production simulator groups only."""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
from emergency_stop import process_identity,shutdown_group,group_members

REQUIRED=frozenset(('gazebo-server','robot-stack','moveit'))
OPTIONAL=frozenset(('gazebo-client','actuator-watchdog','robot-description'))

def read_manifest(path):
 entries=[]
 for line in Path(path).read_text().splitlines():
  parts=line.split('\t')
  if len(parts)!=3:raise RuntimeError('Malformed simulator process manifest')
  name,pid,tick=parts
  if name not in REQUIRED | OPTIONAL:raise RuntimeError('Unexpected managed process: '+name)
  entries.append((name,int(pid),int(tick)))
 if not REQUIRED.issubset({x[0] for x in entries}) or len({x[0] for x in entries})!=len(entries) or len({x[1] for x in entries})!=len(entries):
  raise RuntimeError('Incomplete or duplicate simulator process manifest')
 return entries

def shutdown_manifest(path, *, shutdown=shutdown_group, identity=process_identity, members=group_members):
 entries=read_manifest(path)
 # The watchdog invokes this fallback from its own group; it must not kill itself.
 entries=[entry for entry in entries if not (entry[0]=='actuator-watchdog' and entry[1]==os.getpgrp())]
 # An unverifiable group must not prevent stopping other verified groups.
 # Never signal an identity-mismatched group.
 initial_arm=any(entry[0]=='robot-description' for entry in entries)
 verified=[];results={}
 for name,pid,tick in entries:
  current=identity(pid)
  if current is None and initial_arm and name=='robot-stack' and not members(pid):
   # The controller-only launch can exit once all spawners have finished.
   results[name]={'terminated':True,'already_stopped':True}
  elif current is None or current['pgrp']!=pid or current['start_tick']!=tick:
   results[name]={'terminated':False,'error':'managed identity unavailable or changed'}
  else:verified.append((name,pid,tick))
 def stop(entry):
  name,pid,tick=entry
  try:return name,shutdown(pid,tick)
  except Exception as exc:return name,{'terminated':False,'error':str(exc)}
 if verified:
  with ThreadPoolExecutor(max_workers=len(verified)) as pool:results.update(dict(pool.map(stop,verified)))
 # Fail closed even if a helper claimed success but a group remains.
 remaining={name:members(pid) for name,pid,_ in entries}
 return {'terminated':all(results[n].get('terminated') and not remaining[n] for n,_,_ in entries),
         'groups':results,'remaining':remaining}
