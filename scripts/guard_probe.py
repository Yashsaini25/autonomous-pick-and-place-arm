"""Check the guard attached to the sole active simulator manifest."""
import sys
from pathlib import Path
root=Path(sys.argv[1]);sys.path.insert(0,str(root/'experiments/cylinder_sorting/2026-12-03_batch18b'))
from guard_client import attach_active
profile='provisional_actuators' if sys.argv[3]=='provisional' else 'realistic_mass_only'
attach_active(root,profile).check()
print('Independent actuator guard ready for',profile)
