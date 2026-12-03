"""Cross-process admission lock shared by command submission and fault latch."""
import contextlib,fcntl,os,time
from pathlib import Path
class CommandInterlock:
 def __init__(self,directory):self.path=Path(directory)/'admission.lock'
 @contextlib.contextmanager
 def locked(self,timeout=6.):
  fd=os.open(self.path,os.O_CREAT|os.O_RDWR,0o600);deadline=time.monotonic()+timeout
  try:
   while True:
    try:fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB);break
    except BlockingIOError:
     if time.monotonic()>=deadline:raise TimeoutError('Motion admission lock timed out')
     time.sleep(.005)
   try:yield
   finally:fcntl.flock(fd,fcntl.LOCK_UN)
  finally:os.close(fd)
