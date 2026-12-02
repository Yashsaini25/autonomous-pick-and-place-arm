"""Bounded, resumable planning-only paired regressions after priority cases."""
import json,os,signal,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent
CASES=[20,*range(21,31),1,2,3,4,5,6,7,9,11,15]
def memory():return next(int(x.split()[1])/1024 for x in Path('/proc/meminfo').read_text().splitlines() if x.startswith('MemAvailable:'))
def atomic(value):
 p=HERE/'remaining_progress.json';tmp=p.with_suffix('.tmp')
 with tmp.open('w') as f:json.dump(value,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
 os.replace(tmp,p)
def main():
 deadline=time.monotonic()+1500;done=[]
 for n in CASES:
  for mode in ('baseline','improved'):
   path=HERE/f'{n:02}_{mode}.json'
   if path.exists():done.append([n,mode]);continue
   if time.monotonic()>=deadline:
    atomic({'completed':done,'next':[n,mode],'reason':'bounded 1500-second regression budget'});return
   m=memory()
   if m<1024:raise RuntimeError('Available memory below 1 GiB; mandatory stop')
   if m<1536:print('Warning: available memory below 1.5 GiB',flush=True)
   log=HERE/f'{n:02}_{mode}.process.log'
   with log.open('w') as stream:
    proc=subprocess.Popen([sys.executable,'-u',str(HERE/'regress.py'),str(n),mode],stdout=stream,stderr=subprocess.STDOUT)
    try:code=proc.wait(timeout=240)
    except subprocess.TimeoutExpired:
     proc.send_signal(signal.SIGINT)
     try:proc.wait(timeout=15)
     except subprocess.TimeoutExpired:raise RuntimeError(f'Planning process {proc.pid} did not stop; hold for review')
     raise RuntimeError(f'Case {n} {mode} timed out; hold for review')
   if code:raise RuntimeError(f'Case {n} {mode} exited {code}; hold for review')
   done.append([n,mode]);atomic({'completed':done,'next':None,'reason':None});print('Completed',n,mode,flush=True)
 atomic({'completed':done,'next':None,'reason':'complete'})
if __name__=='__main__':main()
