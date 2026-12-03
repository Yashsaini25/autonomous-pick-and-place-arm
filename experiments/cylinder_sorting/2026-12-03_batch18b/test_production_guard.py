"""Exercise the actual supervisor poll path without ROS or simulator motion."""
import json,tempfile,threading,time,unittest
from pathlib import Path
from types import SimpleNamespace
from production_guard import ProductionGuard
from effort_monitor import EffortPolicy
class Fault:
 def __init__(self):self.reason=None
 def trigger(self,reason):self.reason=self.reason or reason
class TestProductionGuard(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();p=Path(self.tmp.name);self.g=ProductionGuard.__new__(ProductionGuard)
  self.g.directory=p;self.g.ready_path=p/'ready';self.g.lock=threading.Lock();self.g.policy=EffortPolicy();self.g.ready=False;self.g.last_log=0;self.g.last_heartbeat=0;self.g.log_period=.2;self.g.fault=Fault();self.events=[];self.g.record=self.events.append;self.g.world='empty';self.g.profile='realistic_mass_only'
  now=time.monotonic();self.g.data=dict(joint_stamp=now,arm_stamp=now,position=[0.]*5,velocity=[0.]*5,wrench=[0.]*5,command_position=[0.]*5,command_velocity=[0.]*5,tracking_error=[0.]*5)
 def tearDown(self):self.tmp.cleanup()
 def test_normal_and_stale(self):
  self.g.poll();self.assertTrue(self.g.ready);self.assertTrue((self.g.directory/'guard_heartbeat.json').exists())
  self.g.data['joint_stamp']-=2;self.g.poll();self.assertIn('stale',self.g.fault.reason)
 def test_tracking_and_suspected_overload(self):
  self.g.poll();self.g.data['tracking_error'][1]=.021;self.g.poll();self.assertIn('0.02',self.g.fault.reason)
  event=next(x for x in self.events if x['event']=='guard_fault_sample');self.assertEqual(event['sample']['tracking_error'][1],.021);self.assertIn('0.02',event['policy']['stop'])
 def test_missing_feedback_cannot_authorize(self):
  self.g.data={};self.g.poll();self.assertFalse(self.g.ready);self.assertFalse((self.g.directory/'guard_heartbeat.json').exists())
if __name__=='__main__':unittest.main()
