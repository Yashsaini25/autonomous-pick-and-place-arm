"""Restore sample 14 with a fresh identity and guarded return to saved start."""
import json,shutil,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent
sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-03_batch17e'));sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
from identities import IdentityLedger
from memory_watch import MemoryWatch
import restart_recovery
ledger_path=HERE/'calibrated_identities.json';state_path=HERE/'calibrated_preparation.json'
if ledger_path.exists() or state_path.exists():raise RuntimeError('Preparation already started; reconcile before continuing')
shutil.copyfile(ROOT/'experiments/cylinder_sorting/2026-12-03_batch18a/identities.json',ledger_path);ledger=IdentityLedger(ledger_path);identity=ledger.reserve(14);ledger.update(identity,state='spawn_pending')
state={'sample':14,'identity':identity,'phase':'scene_restore_started','complete':False};state_path.write_text(json.dumps(state,indent=2)+'\n')
watch=MemoryWatch(HERE/'calibrated_preparation.memory.jsonl',lambda:state['phase'],rss_ceiling_mib=512);watch.start()
try:
 restart_recovery.HERE=HERE;restart_recovery.restore_and_return(identity,watch)
 watch.check();ledger.update(identity,state='active',unresolved_spawn=False);state.update(phase='complete',complete=True);state_path.write_text(json.dumps(state,indent=2)+'\n');print(json.dumps(state),flush=True)
except BaseException as error:
 state.update(phase='stopped',error=str(error));state_path.write_text(json.dumps(state,indent=2)+'\n');raise
finally:watch.close()
