"""One approved realistic-mass Gazebo qualification; no repeats."""
import json,os,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent;sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-03_batch17e'));sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy,pilot,one_cycle as w
from gz.transport import Node
from freshness import FeedbackMonitor
from instance_backend import Backend
from identities import IdentityLedger
from memory_watch import MemoryWatch
from batch_runner import boundary_diagnostics,available_mib,runner_rss_mib
out=HERE/'calibrated_qualification.json';result_path=HERE/'calibrated_qualification_result.json'
if out.exists() or result_path.exists():raise RuntimeError('Qualification already attempted; no repeats')
prep=json.loads((HERE/'calibrated_preparation.json').read_text());identity=prep['identity'];w.require(prep['complete'],'Scene preparation is not complete')
item=IdentityLedger(HERE/'identities.json')._load()['instances'][identity];w.require(item['state']=='active' and not item.get('unresolved_spawn'),'Cylinder operation unresolved')
def log(e):
 with (HERE/'calibrated_qualification_events.jsonl').open('a') as f:f.write(json.dumps({'wall_unix_s':time.time(),**e})+'\n');f.flush();os.fsync(f.fileno())
pilot.log=log
watch=MemoryWatch(HERE/'calibrated_qualification.memory.jsonl',lambda:'qualification preflight',rss_ceiling_mib=512);watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch;feedback=FeedbackMonitor(lambda _:None,lambda:'qualification preflight',HERE/'calibrated_preflight_feedback.jsonl');cycle=None;started=time.monotonic();error=None;outcome='ABORTED'
try:
 backend=Backend(node,Node());pilot.preflight(node,backend,feedback,identity,allow_cancel_check=True);pilot.verify_spec(backend,pilot.mk_spec(pilot.samples()[1],identity));feedback.close();feedback=None
 cycle=pilot.PilotCycle(node,Node(),out,w.load(),13,cylinder_id=identity);cycle.pilot_next_sample=None;cycle.pilot_next_pick=None
 watch.phase=lambda:cycle.phase;cycle.record.update(profile='provisional_actuators',qualification=True,sample_index=14,cylinder_identity=identity,memory_before_mib=available_mib(),runner_rss_before_mib=runner_rss_mib(),actual_pick_xyz_m=w.xyz(cycle.models[identity]));cycle.run();w.require(cycle.record.get('complete'),'Qualification did not complete');outcome='SUCCESS'
except BaseException as exc:
 error=str(exc) or type(exc).__name__
 if cycle is not None:cycle.record['stop_reason']=error;cycle.save()
 raise
finally:
 if cycle is not None:
  cycle.record.update(wall_time_s=time.monotonic()-started,memory_after_mib=available_mib(),runner_rss_after_mib=runner_rss_mib());cycle.save();cycle.close()
  d=cycle.record;record={'sample':14,'identity':identity,'outcome':outcome,'physical':'SUCCESS' if d.get('drop',{}).get('contained') is True else 'UNKNOWN','reason':error,'duration_s':time.monotonic()-started,'release_error_mm':d.get('release_error_mm'),'hold_duration_s':d.get('hold_duration_s'),'planning_wall_s':d.get('planning_wall_s',{}),'first_lift_mm':d.get('first_lift_mm'),'total_lift_mm':d.get('total_lift_mm'),'drop':d.get('drop'),'reset_complete':bool(d.get('reset_complete')),'boundary':boundary_diagnostics()};result_path.write_text(json.dumps(record,indent=2)+'\n')
 if feedback is not None:feedback.close()
 node.destroy_node();rclpy.shutdown();watch.close()
