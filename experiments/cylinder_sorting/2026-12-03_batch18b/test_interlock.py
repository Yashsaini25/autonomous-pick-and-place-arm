import json,tempfile,threading,time,unittest
from pathlib import Path
from unittest.mock import patch
from guard_client import GuardClient
from command_interlock import CommandInterlock
class Future:
 def done(self):return True
 def result(self):return object()
class Client:
 def __init__(self,entered):self.entered=entered;self.calls=0
 def send_goal_async(self,goal,feedback_callback=None):self.calls+=1;self.entered.set();return Future()
class Tests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.p=Path(self.tmp.name);self.guard=GuardClient(self.p,42,123);(self.p/'guard_heartbeat.json').write_text(json.dumps({'pid':42,'wall_monotonic_s':time.monotonic()}))
 def tearDown(self):self.tmp.cleanup()
 def test_fault_during_admission(self):
  entered=threading.Event();finish=threading.Event();latched=threading.Event();paused=threading.Event();client=Client(entered);errors=[]
  def spin(*a,**kw):finish.wait(2.)
  def submit():
   try:self.guard.submit(None,client,None,None)
   except Exception as e:errors.append(str(e))
  def fault():
   paused.set() # The real pause thread does not wait for the admission lock.
   with CommandInterlock(self.p).locked():
    (self.p/'emergency_latch.json').write_text('{}');latched.set()
  with patch('guard_client.process_identity',return_value={'start_tick':123,'state':'S'}),patch('rclpy.spin_until_future_complete',side_effect=spin):
   t=threading.Thread(target=submit);t.start();self.assertTrue(entered.wait(1));f=threading.Thread(target=fault);f.start();self.assertTrue(paused.wait(1));self.assertFalse(latched.wait(.05));finish.set();t.join(2);f.join(2);self.assertTrue(latched.is_set());self.assertFalse(errors)
   with self.assertRaisesRegex(RuntimeError,'latched'):self.guard.submit(None,client,None,None)
  self.assertEqual(client.calls,1)
if __name__=='__main__':unittest.main()
