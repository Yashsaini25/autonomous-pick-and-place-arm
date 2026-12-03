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
  result=p.evaluate(1.42,s);self.assertEqual(result['near_reaction'][0]['joint'],'joint_4');self.assertIsNone(result['stop']);self.assertEqual(result['suspected'],[]);self.assertEqual(len(result['new_observations']),1)
  self.assertEqual(p.evaluate(1.43,s)['new_observations'],[])
  s['tracking_error'][3]=.011;self.assertIn('elevated tracking',p.evaluate(1.44,s)['stop'])
 def test_stalled_near_limit(self):
  p=EffortPolicy();s=sample(1.);s['wrench'][3]=.17;s['command_velocity'][3]=.1
  p.evaluate(1.,s);self.assertIsNone(p.evaluate(1.21,s)['stop']);self.assertIn('stalled',p.evaluate(1.72,s)['stop'])
 def test_drift_near_limit(self):
  p=EffortPolicy();s=sample(1.);s['wrench'][3]=.17;p.evaluate(1.,s);s['position'][3]=.011
  self.assertIn('drift',p.evaluate(1.21,s)['stop'])
if __name__=='__main__':unittest.main()
