"""Independent watchdog for the independent actuator-feedback supervisor.

A dead/stale guard causes a latched pause; no automatic restart or unpause.
"""
import argparse,json,os,subprocess,sys,time
from pathlib import Path
from gz.transport import Node as GzNode
from emergency_stop import FaultLatch,PauseVerifier,discover_world
from managed_shutdown import shutdown_manifest
from command_interlock import CommandInterlock
HERE=Path(__file__).resolve().parent

def run(manifest,directory):
 directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
 gz=GzNode();world=discover_world(gz);pause=PauseVerifier(gz,world);interlock=CommandInterlock(directory)
 def record(event):
  event={'wall_unix_s':time.time(),**event}
  if event.get('event')=='fault_latched':
   (directory/'fault_pending').touch(exist_ok=True)
   with interlock.locked(timeout=6.):
    tmp=directory/'watchdog_latch.tmp';tmp.write_text(json.dumps(event)+'\n');os.replace(tmp,directory/'watchdog_latch.json')
  with (directory/'watchdog_events.jsonl').open('a') as f:f.write(json.dumps(event,allow_nan=False)+'\n');f.flush()
 # Cancellation is handled by guard while alive. If it is dead, physics pause is
 # the first action; startup/runner must not submit while heartbeat is absent.
 fault=FaultLatch(pause,lambda:{'guard_unavailable':True},lambda:shutdown_manifest(manifest),record)
 process=subprocess.Popen([sys.executable,str(HERE/'production_guard.py'),'--manifest',str(manifest),'--directory',str(directory)])
 started=time.monotonic();was_ready=False
 try:
  while True:
   now=time.monotonic();pending=(directory/'fault_pending').exists() or (directory/'emergency_latch.json').exists()
   if pending:
    # Allow the guard its bounded pause/shutdown window. If it exits, inspect
    # independent evidence; if absent, watchdog issues its own stop.
    if process.poll() is not None:
     try:events=[json.loads(line) for line in (directory/'guard_events.jsonl').read_text().splitlines()]
     except (OSError,ValueError):events=[]
     confirmed=any(e.get('event')=='pause_result' and e.get('confirmation',{}).get('verified') for e in events)
     stopped=any(e.get('event')=='shutdown_fallback' and e.get('result',{}).get('terminated') for e in events)
     if not (confirmed or stopped):fault.trigger('guard exited without verified emergency stop');fault.done.wait(20.)
     return False
   elif process.poll() is not None:
    fault.trigger('actuator feedback guard exited unexpectedly');fault.done.wait(20.);return False
   else:
    try:
     hb=json.loads((directory/'guard_heartbeat.json').read_text());age=now-float(hb['wall_monotonic_s'])
     if hb.get('pid')!=process.pid or age>1.:raise ValueError('stale or mismatched heartbeat')
     was_ready=True
    except (OSError,ValueError,KeyError,TypeError):
     if was_ready or now-started>20.:
      fault.trigger('actuator feedback guard heartbeat unavailable');fault.done.wait(20.);return False
   time.sleep(.05)
 finally:pause.close()

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--manifest',required=True);p.add_argument('--directory',required=True);a=p.parse_args();sys.exit(0 if run(a.manifest,a.directory) else 2)
