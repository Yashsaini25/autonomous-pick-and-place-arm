import unittest
from effort_monitor import EffortPolicy

def sample(t):
 return dict(joint_stamp=t,arm_stamp=t,position=[0.]*5,velocity=[0.]*5,wrench=[0.]*5,command_position=[0.]*5,command_velocity=[0.]*5,tracking_error=[0.]*5)
class PolicyTest(unittest.TestCase):
 def test_normal_and_stale(self):
  p=EffortPolicy();s=sample(1.);self.assertIsNone(p.evaluate(1.,s)['stop']);self.assertIn('stale',p.evaluate(2.01,s)['stop'])
 def test_invalid(self):
  s=sample(1.);s['wrench'][2]=float('nan');self.assertIn('invalid',EffortPolicy().evaluate(1.,s)['stop'])
 def test_tracking(self):
  s=sample(1.);s['tracking_error'][0]=.0201;self.assertIn('0.02',EffortPolicy().evaluate(1.,s)['stop'])
 def test_sustained_and_reset(self):
  p=EffortPolicy();s=sample(1.);s['wrench'][3]=.17
  self.assertIsNone(p.evaluate(1.,s)['stop']);self.assertIsNone(p.evaluate(1.1,s)['stop'])
  s['wrench'][3]=0.;p.evaluate(1.2,s);s['wrench'][3]=.17;p.evaluate(1.21,s)
  result=p.evaluate(1.42,s);self.assertEqual(result['suspected'][0]['joint'],'joint_4')
if __name__=='__main__':unittest.main()
