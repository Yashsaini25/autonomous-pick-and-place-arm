"""Exercise name, units and missing/invalid effort handling without ROS nodes."""
import math,sys,threading,unittest
from pathlib import Path
from types import SimpleNamespace as S
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'2026-12-01_batch16'))
from freshness import FeedbackMonitor

class Capture(unittest.TestCase):
 def setUp(self):
  self.f=FeedbackMonitor.__new__(FeedbackMonitor);self.f.lock=threading.Lock();self.f.data={};self.f.phase=lambda:'test';self.f.on_arm=lambda msg:None;self.f.record=lambda event:None
 def test_joint_order_and_invalid(self):
  m=S(name=['joint_5','joint_3','joint_1','joint_4','joint_2'],velocity=[5.,3.,1.,4.,2.],effort=[.05,.03,.01,.04,.02],header=S(stamp=S(sec=3,nanosec=200000000)))
  self.f.joints(m);d=self.f.snapshot();self.assertEqual(d['joint_wrench'],[.01,.02,.03,.04,.05]);self.assertEqual(d['joint_velocity'],[1.,2.,3.,4.,5.]);self.assertAlmostEqual(d['joint_sim_stamp'],3.2)
  m.effort[0]=math.nan;self.f.joints(m);self.assertEqual(self.f.snapshot()['joint_wrench'],[])
 def test_controller_tracking_is_synchronized(self):
  v=S(positions=[0.]*5,velocities=[0.]*5);ref=S(positions=[.01]*5,velocities=[.02]*5);error=S(positions=[.01]*5)
  m=S(joint_names=['joint_%d'%x for x in range(1,6)],feedback=v,reference=ref,error=error,header=S(stamp=S(sec=5,nanosec=0)))
  self.f.arm(m);d=self.f.snapshot();self.assertEqual(d['tracking_error'],[.01]*5);self.assertEqual(d['arm_sim_stamp'],5.)
if __name__=='__main__':unittest.main()
