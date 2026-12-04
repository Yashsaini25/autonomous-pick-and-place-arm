"""Headless bounded test of the installed DART mimic behavior; no robot model."""
import json,os,signal,subprocess,sys,threading,time
from pathlib import Path
from gz.transport import Node
from gz.msgs.model_pb2 import Model
HERE=Path(__file__).resolve().parent
available=int(next(line.split()[1] for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:')))
if available<1048576:raise RuntimeError('Available memory below 1 GiB')
if available<1572864:print('Warning: available memory below 1.5 GiB',flush=True)
if subprocess.run(['pgrep','-x','gz-sim-main'],stdout=subprocess.DEVNULL).returncode==0:raise RuntimeError('An existing Gazebo server is running')
log=(HERE/'mimic_probe.log').open('w');proc=subprocess.Popen(['gz','sim','-s','-r',str(HERE/'mimic_probe.sdf')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
stop=threading.Event();monitor=[];rows=[];node=Node()
def memory():
 while not stop.wait(1.):
  try:
   m={s[0].rstrip(':'):int(s[1]) for line in Path('/proc/meminfo').read_text().splitlines() if (s:=line.split()) and s[0].rstrip(':') in ('MemAvailable','SwapFree','SwapTotal')};monitor.append({'wall':time.time(),'available_kib':m['MemAvailable'],'swap_used_kib':m['SwapTotal']-m['SwapFree']})
   if m['MemAvailable']<1572864:print('Warning: available memory below 1.5 GiB',flush=True)
   if m['MemAvailable']<1048576:os.killpg(proc.pid,signal.SIGINT);return
  except Exception:os.killpg(proc.pid,signal.SIGINT);return
thread=threading.Thread(target=memory,daemon=True);thread.start();start=time.monotonic()
try:
 topic=None
 while time.monotonic()-start<15 and proc.poll() is None:
  topics=node.topic_list();matches=[t for t in topics if t.endswith('/model/probe/joint_state')]
  if matches:topic=matches[0];break
  time.sleep(.1)
 if topic is None:raise RuntimeError('Probe joint-state topic unavailable')
 def receive(msg):
  joints={j.name:{'position':j.axis1.position,'velocity':j.axis1.velocity} for j in msg.joint}
  if 'driver' in joints and 'follower' in joints:rows.append({'wall':time.time(),'joints':joints})
 node.subscribe(Model,topic,receive);deadline=time.monotonic()+5
 while time.monotonic()<deadline and proc.poll() is None:time.sleep(.05)
 node.unsubscribe(topic)
 if len(rows)<5:raise RuntimeError('Insufficient joint feedback')
 engine=[]
 for path in Path('/proc').iterdir():
  if not path.name.isdigit():continue
  try:
   raw=(path/'stat').read_text();fields=raw[raw.rfind(')')+2:].split()
   if int(fields[2])==proc.pid:
    engine += [line.split()[-1] for line in (path/'maps').read_text().splitlines() if 'libgz-physics-dartsim-plugin' in line]
  except (OSError,ValueError,IndexError):continue
 first,last=rows[0],rows[-1];result={'engine_libraries':sorted(set(engine)),'topic':topic,'samples':len(rows),'first':first,'last':last,'driver_delta_rad':last['joints']['driver']['position']-first['joints']['driver']['position'],'follower_delta_rad':last['joints']['follower']['position']-first['joints']['follower']['position'],'memory':monitor}
 (HERE/('mimic_probe'+os.environ.get('BATCH18C_SUFFIX','')+'.json')).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
finally:
 stop.set();thread.join(timeout=2)
 if proc.poll() is None:
  os.killpg(proc.pid,signal.SIGINT)
  try:proc.wait(timeout=5)
  except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 log.close()
