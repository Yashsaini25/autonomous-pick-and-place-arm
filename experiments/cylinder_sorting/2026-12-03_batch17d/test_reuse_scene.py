"""Read-only production preview cache test, with deliberate private mutations."""
import json,sys
from pathlib import Path
from copy import deepcopy
ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy
from moveit_msgs.msg import AttachedCollisionObject
import one_cycle as w
from memory_watch import MemoryWatch
ID='sorting_cylinder_20261129_020_fdf1e61427624ae0a46aad3c625be3c3'
HERE=Path(__file__).parent
rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();watch=MemoryWatch(HERE/'scene_refresh.memory.jsonl',rss_ceiling_mib=512);watch.start();node.memory_watch=watch
try:
 a=w.drop.Preview(node,cylinder_id=ID);original=deepcopy(a.live.allowed_collision_matrix);names={x.id for x in a.live.world.collision_objects}
 assert 'sorting_bin_red' in names and ID in names
 a.live.world.collision_objects.clear();a.live.allowed_collision_matrix.entry_names.clear();a.initial.attached_collision_objects.append(AttachedCollisionObject())
 b=w.drop.Preview(node,cylinder_id=ID)
 result={'model_reused':a.model is b.model,'kinematics_rebuilt':a.kin is not b.kin,'scene_refreshed':a.live is not b.live,'robot_state_refreshed':a.initial is not b.initial,'object_identities_restored':{x.id for x in b.live.world.collision_objects}==names,'acm_refreshed':b.live.allowed_collision_matrix==original,'attachments_refreshed':not b.initial.attached_collision_objects}
 assert all(result.values()),result
 (HERE/'scene_refresh.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
finally:node.destroy_node();rclpy.shutdown();watch.close()
