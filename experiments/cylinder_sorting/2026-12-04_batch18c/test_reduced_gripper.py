import unittest
import numpy as np
from reduced_gripper import ReducedGripper,ScalarServo,contact_step,fourbar
class Tests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.r=ReducedGripper()
 def test_opposite_equal_gears(self):
  for theta in np.linspace(0,1.14,21):
   q=self.r.coordinates(theta);self.assertAlmostEqual(q[0],-theta,places=10);self.assertAlmostEqual(q[1],theta,places=10)
 def test_gap_and_virtual_work(self):
  theta=.8;j,dg=self.r.jacobian(theta);h=1e-6
  self.assertAlmostEqual(dg,(self.r.gap(theta+h)-self.r.gap(theta-h))/(2*h),places=6)
  load=np.array([.01,.02,-.03,.04,-.05,.06]);self.assertAlmostEqual(self.r.virtual_load(theta,load),float(j@load),places=12)
 def test_one_input_limit_and_opposing_load(self):
  servo=ScalarServo(self.r);result=servo.step(.5,0,1.1,[0]*6,.001);self.assertLessEqual(abs(result['servo_torque_nm']),.17);self.assertGreater(result['velocity'],0)
  j,_=self.r.jacobian(.5);load=-.3*j/(j@j);result=servo.step(.5,0,1.1,load,.001);self.assertLess(result['velocity'],0)
 def test_compliant_contact_load_is_reaction(self):
  servo=ScalarServo(self.r);free=contact_step(servo,.7,0.,1.,.020,500.,.001);loaded=contact_step(servo,1.,0.,1.,.020,500.,.001)
  self.assertEqual(free['modeled_normal_n'],0.);self.assertGreater(loaded['modeled_normal_n'],0.);self.assertLess(loaded['contact_reaction_nm'],0.);self.assertLessEqual(abs(loaded['servo_torque_nm']),.17)
 def test_bad_inputs(self):
  with self.assertRaises(ValueError):self.r.coordinates(1.2)
  with self.assertRaises(ValueError):ScalarServo(self.r,limit=-1)
if __name__=='__main__':unittest.main()
