import json,tempfile,time,unittest
from pathlib import Path
from unittest.mock import patch
from guard_client import GuardClient
class TestGuardClient(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.p=Path(self.tmp.name);self.client=GuardClient(self.p,42,123)
  (self.p/'guard_heartbeat.json').write_text(json.dumps({'pid':42,'wall_monotonic_s':time.monotonic()}))
 def tearDown(self):self.tmp.cleanup()
 def test_ready_latch_and_exit(self):
  with patch('guard_client.process_identity',return_value={'start_tick':123,'state':'S'}):
   self.client.check();(self.p/'emergency_latch.json').write_text('{}')
   with self.assertRaisesRegex(RuntimeError,'latched'):self.client.check()
  (self.p/'emergency_latch.json').unlink()
  with patch('guard_client.process_identity',return_value=None):
   with self.assertRaisesRegex(RuntimeError,'not alive'):self.client.check()
 def test_stale_and_reused(self):
  (self.p/'guard_heartbeat.json').write_text(json.dumps({'pid':42,'wall_monotonic_s':time.monotonic()-2}))
  with patch('guard_client.process_identity',return_value={'start_tick':123,'state':'S'}):
   with self.assertRaisesRegex(RuntimeError,'stale'):self.client.check()
  with patch('guard_client.process_identity',return_value={'start_tick':124,'state':'S'}):
   with self.assertRaisesRegex(RuntimeError,'not alive'):self.client.check()
if __name__=='__main__':unittest.main()
