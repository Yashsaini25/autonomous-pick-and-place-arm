"""Recycle evaluation runners only after an independently checked boundary."""
import fcntl,json,os,subprocess,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
PROGRESS=HERE/'progress.json'

def run(script,*args):
 result=subprocess.run([sys.executable,'-u',str(HERE/script),*args],check=False)
 if result.returncode:raise RuntimeError(f'{script} stopped with exit code {result.returncode}; hold for review')

def main():
 with (HERE/'session_supervisor.lock').open('a') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  while True:
   state=json.loads(PROGRESS.read_text())
   if state['next_sample']>20:print('Evaluation complete',flush=True);return
   if state.get('stopped') or state.get('in_progress'):raise RuntimeError('Stopped or interrupted progress requires review')
   run('batch_runner.py','--boundary-only')
   state=json.loads(PROGRESS.read_text());start=state['next_sample']
   count=9-start if 6<=start<=8 else 5
   run('batch_runner.py','--batch','--max-trials',str(count))
   after=json.loads(PROGRESS.read_text())
   if after.get('stopped') or after.get('in_progress') or after['next_sample']<=start:
    raise RuntimeError('Runner did not finish at a clean boundary')
   run('batch_runner.py','--boundary-only')
   diagnostics=HERE/'boundary_diagnostics.jsonl'
   if diagnostics.exists():
    rows=[json.loads(line) for line in diagnostics.read_text().splitlines()]
    recent=[x['after_cleanup']['rss_mib'] for x in rows if start<=x['trial']<after['next_sample']]
    if len(recent)>=3 and all(b-a>=10. for a,b in zip(recent[-3:],recent[-2:])):
     after['stopped']=f'Runner RSS grew at successive clean boundaries: {recent[-3:]}'
     tmp=PROGRESS.with_suffix('.json.tmp')
     with tmp.open('w') as stream:json.dump(after,stream,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())
     os.replace(tmp,PROGRESS)
     raise RuntimeError(after['stopped']+'; inspect before another runner session')
   print(f'Clean runner session ended after sample {after["next_sample"]-1}',flush=True)
if __name__=='__main__':main()
