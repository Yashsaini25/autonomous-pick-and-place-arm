"""One fresh, monitored runner per trial; never resumes an interrupted trial."""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent;B16=ROOT/'experiments/cylinder_sorting/2026-12-01_batch16';sys.path.insert(0,str(B16))
from memory_watch import snapshot,processes
from batch_runner import sustained_growth
STATE=HERE/'progress.json'
def event(value):
 with (HERE/'supervisor.jsonl').open('a') as f:f.write(json.dumps({'wall_unix_s':time.time(),**value})+'\n');f.flush();os.fsync(f.fileno())
def run(mode,n=None):
 args=[sys.executable,'-u',str(HERE/'pilot.py'),mode]+(['--trial',str(n)] if n else [])
 name=f'{mode}_{n or 0}';path=HERE/f'{name}.runner.log';begin=snapshot();start=time.monotonic()
 with path.open('a') as f:
  f.write(f'\n--- {mode} {n} process starting at {time.time()} ---\n');f.flush()
  proc=subprocess.Popen(args,stdout=f,stderr=subprocess.STDOUT)
  event({'event':'process_started','mode':mode,'trial':n,'pid':proc.pid,'system':begin})
  seen_children=set()
  while proc.poll() is None:
   seen_children.update(row['pid'] for row in processes() if row['ppid']==proc.pid)
   time.sleep(5)
   if time.monotonic()-start>20 and int(time.monotonic()-start)%30<5:
    print(f'{name}: active for {time.monotonic()-start:.0f} s',flush=True)
  code=proc.returncode
 memory=HERE/f'{name}.memory.jsonl';entries=[json.loads(x) for x in memory.read_text().splitlines()] if memory.exists() else []
 descendants=seen_children|{x['pid'] for e in entries for x in e.get('relevant_processes',[]) if x.get('ppid')==proc.pid}
 alive=[pid for pid in descendants if Path(f'/proc/{pid}').exists()]
 end=snapshot();peak=max((e.get('runner_rss_kib',0) for e in entries),default=0)/1024
 phase_rss=[];last=None
 for e in entries:
  phase=e.get('phase')
  if phase!=last:
   phase_rss.append(e.get('runner_rss_kib',0)/1024);last=phase
 growth=sustained_growth(phase_rss)
 result={'event':'process_exited','mode':mode,'trial':n,'pid':proc.pid,'exit_code':code,'duration_s':time.monotonic()-start,'system_before':begin,'system_after':end,'peak_rss_mib':peak,'phase_boundary_rss_mib':phase_rss,'sustained_growth':growth,'surviving_children':alive};event(result);print(json.dumps(result),flush=True)
 if code or alive or peak>=512:raise RuntimeError(f'{name} failed, exceeded RSS or left child processes; stop and hold')
 if growth:event({'event':'moderate_growth_recycle','trial':n,'rss_mib':phase_rss[-4:]})
 return result

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--resume-safe-boundary',action='store_true');args=parser.parse_args()
 if STATE.exists() and not args.resume_safe_boundary:raise RuntimeError('Existing pilot progress requires explicit reconciliation; refusing automatic rerun')
 preserved=[B16/'progress.json',B16/'trials.csv',B16/'identities.json',ROOT/'experiments/cylinder_sorting/2026-12-03_batch17d/stop.json']
 hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in preserved}
 if args.resume_safe_boundary:
  state=json.loads(STATE.read_text());rows=state.get('results',[])
  if state.get('stopped') or state.get('in_progress') or state.get('next_trial')!=len(rows)+1 or not state.get('current_identity'):
   raise RuntimeError('Restart recovery has not produced a resumable boundary')
  if [row.get('trial') for row in rows]!=list(range(1,state['next_trial'])):raise RuntimeError('Pilot records do not form a contiguous sequence')
  if (HERE/f'trial_{state["next_trial"]:02}.json').exists() or (HERE/f'result_{state["next_trial"]:02}.json').exists():raise RuntimeError('Next trial has a partial record; hold for reconciliation')
  first=state['next_trial']
 else:
  run('setup');first=1
 run('boundary')
 previous=[json.loads(x) for x in (HERE/'supervisor.jsonl').read_text().splitlines()]
 after=[x['system_after']['available_kib']/1024 for x in previous if x.get('event')=='process_exited' and x.get('mode')=='trial' and x.get('exit_code')==0]
 runner=[row['after_cleanup']['rss_mib'] for row in json.loads(STATE.read_text()).get('results',[]) if row.get('after_cleanup',{}).get('rss_mib') is not None]
 for n in range(first,6):
  result=run('trial',n);after.append(result['system_after']['available_kib']/1024)
  state=json.loads(STATE.read_text());row=state['results'][-1];runner.append(row['after_cleanup']['rss_mib'])
  if state.get('stopped'):raise RuntimeError('Pilot stopped: '+state['stopped'])
  run('boundary')
  if len(after)>=4 and sustained_growth([-x for x in after]):raise RuntimeError('Available memory declined by at least 10 MiB in three consecutive sessions')
  if len(runner)>=4 and sustained_growth(runner):raise RuntimeError('Runner RSS increased by at least 10 MiB in three consecutive fresh sessions')
  if any(hashlib.sha256(Path(p).read_bytes()).hexdigest()!=v for p,v in hashes.items()):raise RuntimeError('Historical state unexpectedly changed')
 event({'event':'pilot_complete','historical_hashes':hashes})
if __name__=='__main__':
 try:main()
 except BaseException as error:event({'event':'supervisor_stop','error':str(error)});raise
