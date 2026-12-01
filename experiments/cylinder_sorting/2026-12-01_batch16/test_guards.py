"""Test changed tracking thresholds and stale-feedback behavior without ROS."""
import importlib.util
from pathlib import Path
import gripper_guards as g

def expect(error,actual=0.,start=0.,contact=False,raises=False):
    try:g.check([error],[actual],[start],contact)
    except RuntimeError as exc:
        assert raises,(error,str(exc))
        return str(exc)
    assert not raises,error
    return 'pass'

cases=[('opening normal',.0355,.1,0.,False,False),
       ('opening limit',.0601,.1,0.,False,True),
       ('closure before switch',.035,.1,0.,False,False),
           ('closure after switch active',.035,.1,0.,False,False),
           ('held phase',.0101,.1,0.,True,True),
       ('stall',.1001,.001,0.,False,True)]
for name,error,actual,start,contact,raises in cases:
    print(name,expect(error,actual,start,contact,raises))
spec=importlib.util.spec_from_file_location('freshness_tests',Path(__file__).with_name('test_freshness.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
for args in [('delayed stationary',False,.4,0.,False),('stationary timeout',False,None,0.,True),
             ('moving stale',True,None,0.,True)]:
    print(args[0],m.case(*args)['error'] or 'pass')
