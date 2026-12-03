"""Low-overhead, latched system-memory watchdog with incremental diagnostics."""
import json
from pathlib import Path
import threading
import time
from collections import deque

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
    def __init__(self,path,phase=lambda:'unknown',interval=1.,rss_ceiling_mib=None):
        self.path=Path(path); self.phase=phase; self.interval=interval
        self.stop=threading.Event(); self.low=threading.Event(); self.thread=None
        self.lock=threading.Lock(); self.last=None; self.warned=False
        self.rss_ceiling_kib=None if rss_ceiling_mib is None else rss_ceiling_mib*1024
        self.reason=None
        self.rss_recent=deque(maxlen=32)
    def sample(self):
        data=snapshot(); rows=processes()
        relevant=[row for row in rows if any(term in row['command'].lower() for term in
                  ('python','gz-sim','gazebo','move_group','ros2','robot_state','parameter_bridge'))]
        event={'wall_unix_s':time.time(),'monotonic_s':time.monotonic(),'phase':self.phase(),
               **data,'relevant_processes':relevant}
        rss=next(int(line.split()[1]) for line in Path('/proc/self/status').read_text().splitlines()
                 if line.startswith('VmRSS:'))
        event['runner_rss_kib']=rss
        self.rss_recent.append((event['monotonic_s'],rss))
        while len(self.rss_recent)>1 and event['monotonic_s']-self.rss_recent[0][0]>30.:
            self.rss_recent.popleft()
        if data['available_kib'] < WARNING_KIB:
            event['largest_processes']=rows[:12]
            event['warning']='available memory below 1.5 GiB'
            if not self.warned:
                print('Warning: available memory is below 1.5 GiB.',flush=True)
                self.warned=True
        else:
            self.warned=False
        if data['available_kib'] < STOP_KIB:
            self.reason='Available memory is below 1 GiB; mandatory stop.'
            self.low.set(); event['stop']='available memory below 1 GiB'
        if self.rss_ceiling_kib is not None and rss >= self.rss_ceiling_kib:
            self.reason='Runner RSS reached the 512 MiB ceiling; mandatory stop.'
            self.low.set(); event['stop']='runner RSS ceiling'
        if (self.rss_ceiling_kib is not None and rss >= 384*1024 and len(self.rss_recent)>1
                and rss-self.rss_recent[0][1] >= 128*1024
                and event['monotonic_s']-self.rss_recent[0][0] <= 30.):
            self.reason='Runner RSS rose at least 128 MiB in 30 seconds above 384 MiB; mandatory stop.'
            self.low.set();event['stop']='rapid runner RSS growth'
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
                self.reason=f'Memory monitoring failed; mandatory stop: {exc}';self.low.set()
                with self.lock:self.last={'error':str(exc)}
    def check(self):
        if self.low.is_set():raise RuntimeError(self.reason or 'Memory monitoring failed; mandatory stop.')
    def close(self):
        self.stop.set()
        if self.thread:self.thread.join(timeout=3.)
