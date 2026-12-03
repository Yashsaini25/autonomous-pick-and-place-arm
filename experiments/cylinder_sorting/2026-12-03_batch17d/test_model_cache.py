"""Description changes invalidate the cache; each state gets fresh kinematics."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
from unittest.mock import patch
from robot_arm_control import held_cube_lift as h
with tempfile.TemporaryDirectory() as tmp:
 root=Path(tmp);u=root/'six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';s=root/'six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf';u.parent.mkdir(parents=True);s.parent.mkdir(parents=True);u.write_text('<robot name="one"/>');s.write_text('<robot name="semantic"/>')
 def call(*args):return SimpleNamespace(values=[SimpleNamespace(string_value=u.read_text()),SimpleNamespace(string_value=s.read_text())])
 cache={};made=[]
 def model(*args):v=object();made.append(v);return v
 with patch.object(h,'SRC',root),patch.object(h,'RobotModel',side_effect=model),patch.object(h,'Kinematics',side_effect=lambda doc,state:(doc.get('name'),state)),patch('robot_arm_control.mass_profile.apply',side_effect=lambda xml,mode:xml):
  a,ka=h.load_models(call,'first',model_cache=cache);b,kb=h.load_models(call,'second',model_cache=cache)
  assert a is b and ka[1]=='first' and kb[1]=='second' and len(made)==1
  u.write_text('<robot name="two"/>');c,kc=h.load_models(call,'third',model_cache=cache)
  assert c is not a and kc==('two','third') and len(made)==2
  def bad(*args):return SimpleNamespace(values=[SimpleNamespace(string_value='<robot name="stale"/>'),SimpleNamespace(string_value=s.read_text())])
  try:h.load_models(bad,'fourth',model_cache=cache)
  except RuntimeError:pass
  else:raise AssertionError('Description mismatch accepted')
print('model reuse, fresh state, description invalidation and mismatch rejection: PASS')
