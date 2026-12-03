"""Kill only the test-owned feedback guard; verify watchdog pauses Gazebo."""
import json,os,signal,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2];directory=HERE/'guard_watchdog_live';out=HERE/'guard_watchdog_test.json'
if directory.exists() or out.exists():raise RuntimeError('Watchdog test already exists')
manifest=next((ROOT/'logs/sim-processes').glob('*.tsv'))
proc=subprocess.Popen([sys.executable,str(HERE/'guard_watchdog.py'),'--manifest',str(manifest),'--directory',str(directory)],start_new_session=True)
try:
 deadline=time.monotonic()+20
 while time.monotonic()<deadline and not (directory/'guard_ready.json').exists():
  if proc.poll() is not None:raise RuntimeError('Guard watchdog exited before ready')
  time.sleep(.05)
 ready=json.loads((directory/'guard_ready.json').read_text());child=int(ready['pid'])
 status=Path('/proc/%d/status'%child).read_text();ppid=int(next(line.split()[1] for line in status.splitlines() if line.startswith('PPid:')))
 if ppid!=proc.pid:raise RuntimeError('Refusing to stop a guard not owned by this test')
 os.kill(child,signal.SIGKILL);proc.wait(timeout=20.)
 events=[json.loads(x) for x in (directory/'watchdog_events.jsonl').read_text().splitlines()];pause=next((e for e in events if e.get('event')=='pause_result'),None)
 result={'guard_pid':child,'watchdog_pid':proc.pid,'pause':pause,'latch':(directory/'watchdog_latch.json').exists(),'watchdog_exit':proc.returncode};out.write_text(json.dumps(result,indent=2)+'\n')
 if not pause or not pause['confirmation']['verified'] or not result['latch']:raise RuntimeError('Watchdog pause not established')
 print(json.dumps(result))
finally:
 if proc.poll() is None:proc.terminate();proc.wait(timeout=5.)
