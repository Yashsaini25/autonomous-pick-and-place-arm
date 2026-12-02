"""Feedback cleanup removes references to cycle callbacks after shutdown."""
from types import SimpleNamespace as S
from freshness import FeedbackMonitor
calls=[]
monitor=FeedbackMonitor.__new__(FeedbackMonitor)
monitor.on_arm=lambda m:None;monitor.phase=lambda:'cycle'
monitor.node=S(destroy_node=lambda:calls.append('destroy'))
monitor.executor=S(shutdown=lambda timeout_sec:calls.append('shutdown'),remove_node=lambda node:calls.append('remove'))
monitor.thread=S(join=lambda timeout:calls.append('join'))
monitor.close()
assert calls==['shutdown','join','remove','destroy']
assert monitor.on_arm is None and monitor.phase is None
print('feedback executor cleanup clears bound cycle callbacks: PASS')
