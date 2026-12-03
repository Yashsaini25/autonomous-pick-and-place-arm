import threading,time,unittest
from emergency_stop import FaultLatch
class Pause:
 def __init__(self,ok):self.ok=ok;self.called=threading.Event()
 def request(self,timeout):self.called.set();return {'accepted':True}
 def confirm(self,after,timeout):return {'verified':self.ok}
class TestLatch(unittest.TestCase):
 def test_pause_does_not_wait_for_cancel(self):
  gate=threading.Event();p=Pause(True);events=[]
  s=FaultLatch(p,lambda:gate.wait(5),lambda:'unexpected',events.append)
  self.assertTrue(s.trigger('tracking'));self.assertTrue(p.called.wait(1));self.assertTrue(s.done.wait(1));self.assertFalse(s.trigger('second'));self.assertTrue(s.result['verified'])
  with self.assertRaises(RuntimeError):s.require_clear()
  gate.set()
 def test_record_failure_does_not_prevent_pause(self):
  def broken(event):raise OSError('disk full')
  p=Pause(True);s=FaultLatch(p,lambda:None,lambda:None,broken);s.trigger('fault');self.assertTrue(s.done.wait(1));self.assertTrue(s.result['verified']);self.assertEqual(s.record_error,'disk full')
 def test_unconfirmed_pause_invokes_shutdown(self):
  events=[];s=FaultLatch(Pause(False),lambda:None,lambda:{'terminated':True},events.append)
  s.trigger('stale');self.assertTrue(s.done.wait(1));self.assertEqual(s.result['shutdown'],{'terminated':True})

class PolicyIntegration(unittest.TestCase):
 def test_tracking_and_stale_latch(self):
  from effort_monitor import EffortPolicy
  for stale in (False,True):
   p=EffortPolicy();stamp=1.;now=2.1 if stale else 1.
   sample=dict(joint_stamp=stamp,arm_stamp=stamp,position=[0.]*5,velocity=[0.]*5,wrench=[0.]*5,command_position=[0.]*5,command_velocity=[0.]*5,tracking_error=[.021]+[0.]*4 if not stale else [0.]*5)
   reason=p.evaluate(now,sample)['stop'];s=FaultLatch(Pause(True),lambda:None,lambda:None,lambda x:None);self.assertTrue(s.trigger(reason));self.assertTrue(s.done.wait(1));self.assertIsNotNone(s.reason)

if __name__=='__main__':unittest.main()
