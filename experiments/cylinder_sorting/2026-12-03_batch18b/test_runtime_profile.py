import unittest
from runtime_profile import SOURCE,classify,mass,actuator
class Tests(unittest.TestCase):
 def test_three_profiles(self):
  source=SOURCE.read_text();real=mass(source,'realistic')
  self.assertEqual(classify(source),'baseline');self.assertEqual(classify(real),'realistic_mass_only');self.assertEqual(classify(actuator(real,'provisional')),'provisional_actuators')
 def test_unknown_fails_closed(self):
  with self.assertRaises(RuntimeError):classify('<robot name="unknown"/>')
if __name__=='__main__':unittest.main()
