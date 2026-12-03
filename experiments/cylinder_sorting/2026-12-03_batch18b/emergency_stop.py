"""Gazebo pause verification: wall-time bounded, no automatic resume.

This module alone is not a motion-authorizing safety system. The caller must
independently latch faults and arrange cancellation and managed shutdown.
"""
import collections
import threading
import time

class PauseVerifier:
 def __init__(self,node,world,*,clock=time.monotonic):
  from gz.msgs.world_stats_pb2 import WorldStatistics
  self.node=node;self.world=world;self.clock=clock;self.samples=collections.deque(maxlen=64);self.lock=threading.Lock()
  self.topic='/world/'+world+'/stats';self.node.subscribe(WorldStatistics,self.topic,self._receive)
 def _receive(self,msg):
  stamp=msg.sim_time.sec+msg.sim_time.nsec*1e-9
  with self.lock:self.samples.append((self.clock(),bool(msg.paused),stamp,int(msg.iterations)))
 def request(self,timeout=1.):
  from gz.msgs.world_control_pb2 import WorldControl
  from gz.msgs.boolean_pb2 import Boolean
  req=WorldControl();req.pause=True
  result,response=self.node.request('/world/'+self.world+'/control',req,WorldControl,Boolean,int(timeout*1000))
  return {'response_received':bool(result),'accepted':bool(response.data) if result else None}
 def confirm(self,after,timeout=3.,minimum_separation=.2):
  deadline=self.clock()+timeout
  while self.clock()<deadline:
   with self.lock: samples=[s for s in self.samples if s[0]>=after]
   # Only the most recent uninterrupted run of paused samples counts.
   while samples and not samples[0][1]:samples.pop(0)
   for index in range(len(samples)-1,-1,-1):
    if not samples[index][1]:samples=samples[index+1:];break
   if len(samples)>=2:
    first=samples[0];last=samples[-1]
    if last[0]-first[0]>=minimum_separation and last[2]==first[2] and last[3]==first[3]:
     return {'verified':True,'first':first,'last':last}
   time.sleep(.02)
  return {'verified':False}
 def close(self):self.node.unsubscribe(self.topic)

def discover_world(node):
 services=node.service_list()
 matches=[s for s in services if s.startswith('/world/') and s.endswith('/control') and len(s.split('/'))==4]
 if len(matches)!=1:raise RuntimeError('Expected exactly one Gazebo world-control service; found '+str(matches))
 return matches[0].split('/')[2]

class FaultLatch:
 """Latch once, start cancellation and physics stop independently of each other."""
 def __init__(self,pause,cancel,shutdown,record,*,clock=time.monotonic):
  self.pause=pause;self.cancel=cancel;self.shutdown=shutdown;self.record=record;self.clock=clock
  self.record_error=None
  self.lock=threading.Lock();self.reason=None;self.done=threading.Event();self.cancel_done=threading.Event();self.result=None
 def trigger(self,reason):
  with self.lock:
   if self.reason is not None:return False
   self.reason=reason
  # Start pause and cancellation before potentially blocking on disk I/O.
  threading.Thread(target=self._cancel,daemon=True,name='fault-cancel').start()
  threading.Thread(target=self._stop,daemon=True,name='fault-pause').start()
  self._record({'event':'fault_latched','reason':reason,'wall_monotonic_s':self.clock()})
  return True
 def _record(self,event):
  try:self.record(event)
  except Exception as error:self.record_error=str(error)
 def _cancel(self):
  try:self._record({'event':'cancellation_result','result':self.cancel()})
  except Exception as error:self._record({'event':'cancellation_error','error':str(error)})
  finally:self.cancel_done.set()
 def _stop(self):
  try:
   before=self.clock()
   try: reply=self.pause.request(timeout=1.)
   except Exception as error:reply={'error':str(error)}
   try: result=self.pause.confirm(before,timeout=3.)
   except Exception as error:result={'verified':False,'error':str(error)}
   self._record({'event':'pause_result','reply':reply,'confirmation':result})
   if not result.get('verified'):
    result={'verified':False,'shutdown':self.shutdown()}
    self._record({'event':'shutdown_fallback','result':result['shutdown']})
   self.result=result
  except Exception as error:
   self.result={'verified':False,'error':str(error)}
   self._record({'event':'emergency_stop_error','error':str(error)})
  finally:self.done.set()
 def require_clear(self):
  with self.lock:reason=self.reason
  if reason is not None:raise RuntimeError('Emergency stop latched: '+reason)

def process_identity(pid):
 """Return Linux process group, start tick and state; never infer PID identity from name."""
 from pathlib import Path
 try:
  stat=Path('/proc/%d/stat'%pid).read_text();fields=stat[stat.rfind(')')+2:].split()
  return {'state':fields[0],'pgrp':int(fields[2]),'start_tick':int(fields[19])}
 except (OSError,ValueError,IndexError):return None

def group_members(pgid):
 from pathlib import Path
 members=[]
 for p in Path('/proc').iterdir():
  if not p.name.isdigit():continue
  entry=process_identity(int(p.name))
  if entry and entry['pgrp']==pgid and entry['state']!='Z':members.append(int(p.name))
 return members

def shutdown_group(pid,start_tick,timeout=12.):
 """Stop only a verified managed group and verify its non-zombie members exit."""
 import os,signal
 ident=process_identity(pid)
 if ident is None:return {'terminated':False,'members':group_members(pid),'error':'managed group leader absent; cannot verify original group identity'}
 if ident['start_tick']!=start_tick or ident['pgrp']!=pid or os.getpgrp()==pid:
  raise RuntimeError('Managed process-group identity could not be verified')
 known={}
 for sig,period in ((signal.SIGINT, min(4.,timeout/3)),(signal.SIGTERM,min(4.,timeout/3)),(signal.SIGKILL,min(4.,timeout/3))):
  # Save identities before signalling. After the leader exits, signal only
  # matching surviving known members, never a potentially reused process group.
  leader=process_identity(pid)
  if leader and leader['start_tick']==start_tick and leader['pgrp']==pid:
   for child in group_members(pid):
    child_id=process_identity(child)
    if child_id:known[child]=child_id['start_tick']
   try:os.killpg(pid,sig)
   except ProcessLookupError:pass
  else:
   for child,tick in known.items():
    now=process_identity(child)
    if now and now['start_tick']==tick and now['pgrp']==pid and now['state']!='Z':
     try:os.kill(child,sig)
     except ProcessLookupError:pass
  deadline=time.monotonic()+period
  while time.monotonic()<deadline:
   alive=[child for child,tick in known.items() if (now:=process_identity(child)) and now['start_tick']==tick and now['state']!='Z']
   if not alive:
    remaining=group_members(pid)
    return {'terminated':not remaining,'members':remaining}
   time.sleep(.1)
 alive=[child for child,tick in known.items() if (now:=process_identity(child)) and now['start_tick']==tick and now['state']!='Z']
 remaining=group_members(pid)
 return {'terminated':not alive and not remaining,'members':remaining}
