"""Launch and supervise the independent production safety monitor."""
import os,subprocess,sys,time
from pathlib import Path
from emergency_stop import process_identity
from guard_client import GuardClient
HERE=Path(__file__).resolve().parent
class GuardProcess:
 def __init__(self,manifest,directory,timeout=20.):
  self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
  self.log=(self.directory/'guard_process.log').open('a')
  self.process=subprocess.Popen([sys.executable,str(HERE/'production_guard.py'),'--manifest',str(manifest),'--directory',str(directory)],stdout=self.log,stderr=subprocess.STDOUT,start_new_session=True)
  identity=process_identity(self.process.pid)
  if not identity:raise RuntimeError('Could not identify independent guard process')
  self.client=GuardClient(self.directory,self.process.pid,identity['start_tick'])
  deadline=time.monotonic()+timeout
  while time.monotonic()<deadline:
   if self.process.poll() is not None:raise RuntimeError('Independent guard exited before ready')
   if (self.directory/'emergency_latch.json').exists():raise RuntimeError('Independent guard latched a startup fault')
   try:self.client.check();return
   except RuntimeError:time.sleep(.05)
  raise RuntimeError('Independent guard did not become ready')
 def check(self):self.client.check()
 def submit(self,*args):return self.client.submit(*args)
 def close_at_verified_boundary(self):
  if (self.directory/'emergency_latch.json').exists():raise RuntimeError('Faulted guard cannot be automatically cleared or stopped')
  self.check();self.process.terminate()
  try:self.process.wait(timeout=4.)
  except subprocess.TimeoutExpired:raise RuntimeError('Guard shutdown unconfirmed')
  self.log.close()
