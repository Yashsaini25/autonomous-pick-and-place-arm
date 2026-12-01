"""Low-overhead, latched system-memory watchdog with incremental diagnostics."""
import json
from pathlib import Path
import threading
import time

WARNING_KIB = 1536 * 1024
STOP_KIB = 1024 * 1024


def snapshot(proc=Path('/proc')):
    values = {s[0].rstrip(':'): int(s[1]) for line in (proc/'meminfo').read_text().splitlines()
              if (s := line.split()) and s[0].rstrip(':') in ('MemAvailable','SwapTotal','SwapFree')}
    return {'available_kib': values['MemAvailable'],
            'swap_used_kib': values['SwapTotal']-values['SwapFree']}


def processes(proc=Path('/proc')):
    rows=[]
    for path in proc.iterdir():
        if not path.name.isdigit(): continue
        try:
            status={line.split(':',1)[0]:line.split(':',1)[1].strip()
                    for line in (path/'status').read_text().splitlines() if ':' in line}
            command=(path/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace').strip()
            if not command: command=status.get('Name','')
            rss=int(status.get('VmRSS','0 kB').split()[0])
            rows.append({'pid':int(path.name),'ppid':int(status['PPid']),
                         'rss_kib':rss,'command':command[:512]})
        except (OSError, ValueError, KeyError, ProcessLookupError): continue
    return sorted(rows,key=lambda row:row['rss_kib'],reverse=True)


class MemoryWatch:
    def __init__(self,path,phase=lambda:'unknown',interval=1.):
        self.path=Path(path); self.phase=phase; self.interval=interval
        self.stop=threading.Event(); self.low=threading.Event(); self.thread=None
        self.lock=threading.Lock(); self.last=None; self.warned=False
    def sample(self):
        data=snapshot(); rows=processes()
        relevant=[row for row in rows if any(term in row['command'].lower() for term in
                  ('python','gz-sim','gazebo','move_group','ros2','robot_state','parameter_bridge'))]
        event={'wall_unix_s':time.time(),'monotonic_s':time.monotonic(),'phase':self.phase(),
               **data,'relevant_processes':relevant}
        if data['available_kib'] < WARNING_KIB:
            event['largest_processes']=rows[:12]
            event['warning']='available memory below 1.5 GiB'
            if not self.warned:
                print('Warning: available memory is below 1.5 GiB.',flush=True)
                self.warned=True
        else:
            self.warned=False
        if data['available_kib'] < STOP_KIB:
            self.low.set(); event['stop']='available memory below 1 GiB'
        with self.lock:
            with self.path.open('a') as f: f.write(json.dumps(event,allow_nan=False)+'\n'); f.flush()
            self.last=event
        return event
    def start(self):
        self.sample(); self.check()
        self.thread=threading.Thread(target=self._run,name='memory-watch',daemon=True);self.thread.start()
    def _run(self):
        while not self.stop.wait(self.interval):
            try:self.sample()
            except Exception as exc:
                self.low.set()
                with self.lock:self.last={'error':str(exc)}
    def check(self):
        if self.low.is_set():raise RuntimeError('Available memory is below 1 GiB or memory monitoring failed; mandatory stop.')
    def close(self):
        self.stop.set()
        if self.thread:self.thread.join(timeout=3.)
