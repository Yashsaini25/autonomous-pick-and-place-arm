"""Test latching and incremental diagnostics without consuming memory."""
import json,tempfile,time
from pathlib import Path
from unittest.mock import patch
import memory_watch as m

with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)/'memory.jsonl'
    values=[{'available_kib':2*1024*1024,'swap_used_kib':0},
            {'available_kib':1400*1024,'swap_used_kib':123},
            {'available_kib':1000*1024,'swap_used_kib':456}]
    proc=[{'pid':1,'ppid':0,'rss_kib':1,'command':'python test'}]
    with patch.object(m,'snapshot',side_effect=values), patch.object(m,'processes',return_value=proc):
        watch=m.MemoryWatch(path,lambda:'planning',interval=.01)
        watch.start()
        for _ in range(100):
            if watch.low.wait(.01):break
        try:watch.check()
        except RuntimeError as exc:assert 'mandatory stop' in str(exc)
        else:raise AssertionError('Low memory did not latch')
        watch.close()
    events=[json.loads(line) for line in path.read_text().splitlines()]
    assert len(events)>=3 and events[1]['warning'] and events[2]['stop']
    assert events[2]['swap_used_kib']==456 and events[2]['largest_processes']==proc
    assert events[0]['phase']=='planning'
print('independent warning, mandatory latch, process and swap logging: PASS')
with tempfile.TemporaryDirectory() as tmp:
    with patch.object(m,'snapshot',return_value={'available_kib':2*1024*1024,'swap_used_kib':0}), patch.object(m,'processes',return_value=[]):
        watch=m.MemoryWatch(Path(tmp)/'rss.jsonl',rss_ceiling_mib=.001)
        try:watch.start()
        except RuntimeError as exc:assert 'RSS' in str(exc) and 'mandatory stop' in str(exc)
        else:raise AssertionError('Runner RSS limit did not latch')
print('runner RSS ceiling and mandatory latch: PASS')
with tempfile.TemporaryDirectory() as tmp:
    with patch.object(m,'snapshot',return_value={'available_kib':2*1024*1024,'swap_used_kib':0}), patch.object(m,'processes',return_value=[]), patch.object(m.Path,'read_text',side_effect=['VmRSS: 300000 kB\n','VmRSS: 440000 kB\n']):
        watch=m.MemoryWatch(Path(tmp)/'rapid.jsonl',rss_ceiling_mib=512)
        watch.sample();watch.sample()
        try:watch.check()
        except RuntimeError as exc:assert 'rose' in str(exc) and 'mandatory stop' in str(exc)
        else:raise AssertionError('Rapid runner growth did not latch')
print('rapid runner growth mandatory latch: PASS')
