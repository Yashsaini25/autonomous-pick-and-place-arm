"""One new-identity sample 14 preparation after old service termination."""
import json,shutil,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3];PARENT=HERE.parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-03_batch17e'));sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
from identities import IdentityLedger
from memory_watch import MemoryWatch
import restart_recovery
ledger_path=HERE/'identities.json';state_path=HERE/'preparation.json'
if ledger_path.exists() or state_path.exists():raise RuntimeError('Retry preparation already started')
shutil.copyfile(PARENT/'identities.json',ledger_path);ledger=IdentityLedger(ledger_path)
old='sorting_cylinder_20261129_014_a356a24bb1f74a6a84e95df8455b9df8'
ledger.update(old,state='retired',unresolved_remove=False,retirement_reason='old Gazebo server terminated after authorized paused shutdown')
identity=ledger.reserve(14);ledger.update(identity,state='spawn_pending')
state={'sample':14,'identity':identity,'retired_original_identity':old,'phase':'scene_restore_started','complete':False};state_path.write_text(json.dumps(state,indent=2)+'\n')
watch=MemoryWatch(HERE/'preparation.memory.jsonl',lambda:state['phase'],rss_ceiling_mib=512);watch.start()
try:
 restart_recovery.HERE=HERE;restart_recovery.restore_and_return(identity,watch)
 watch.check();ledger.update(identity,state='active',unresolved_spawn=False);state.update(phase='complete',complete=True);state_path.write_text(json.dumps(state,indent=2)+'\n');print(json.dumps(state),flush=True)
except BaseException as error:
 state.update(phase='stopped',error=str(error));state_path.write_text(json.dumps(state,indent=2)+'\n');raise
finally:watch.close()
