import tempfile,unittest
from pathlib import Path
from managed_shutdown import read_manifest,shutdown_manifest

class Tests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.p=Path(self.tmp.name)/'manifest';self.p.write_text('gazebo-server\t11\t111\nrobot-stack\t12\t112\nmoveit\t13\t113\n')
 def tearDown(self):self.tmp.cleanup()
 def test_all_groups_and_survivors(self):
  ids=lambda pid:{'pgrp':pid,'start_tick':pid+100}
  good=shutdown_manifest(self.p,shutdown=lambda p,t:{'terminated':True},identity=ids,members=lambda p:[]);self.assertTrue(good['terminated'])
  bad=shutdown_manifest(self.p,shutdown=lambda p,t:{'terminated':True},identity=ids,members=lambda p:[p] if p==11 else []);self.assertFalse(bad['terminated'])
 def test_reused_identity_blocks_only_that_group(self):
  called=[]
  def identity(p):return {'pgrp':p,'start_tick':0 if p==11 else p+100}
  def shutdown(p,t):called.append(p);return {'terminated':True}
  result=shutdown_manifest(self.p,shutdown=shutdown,identity=identity,members=lambda p:[])
  self.assertFalse(result['terminated']);self.assertEqual(sorted(called),[12,13])
 def test_initial_arm_shutdown_handles_exited_controller_launcher(self):
  self.p.write_text(self.p.read_text()+'robot-description\t14\t114\n')
  for leader,children in ((None,[]),(None,[15]),({'pgrp':12,'start_tick':0},[])):
   with self.subTest(leader=leader,children=children):
    called=[]
    def identity(pid):return leader if pid==12 else {'pgrp':pid,'start_tick':pid+100}
    def shutdown(pid,tick):called.append(pid);return {'terminated':True}
    result=shutdown_manifest(self.p,shutdown=shutdown,identity=identity,
                             members=lambda pid:children if pid==12 else [])
    self.assertEqual(result['terminated'],leader is None and not children)
    self.assertEqual(sorted(called),[11,13,14])
 def test_incomplete_rejected(self):
  self.p.write_text('gazebo-server\t11\t111\n')
  with self.assertRaises(RuntimeError):read_manifest(self.p)
if __name__=='__main__':unittest.main()
