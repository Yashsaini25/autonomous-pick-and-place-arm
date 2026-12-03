"""Read-only reconnect check; does not cancel or send trajectory goals."""
import json,os,sys,time
from dataclasses import replace
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from gz.transport import Node as GazeboNode
import one_cycle as w
from freshness import FeedbackMonitor,finite_slow
from instance_backend import Backend
from identities import IdentityLedger
from memory_watch import MemoryWatch,processes,snapshot
from scene_reconcile import wait_for
ID='sorting_cylinder_20261129_020_fdf1e61427624ae0a46aad3c625be3c3'
def main():
 watch=MemoryWatch(HERE/'boundary_memory.jsonl',lambda:'boundary');watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch;feedback=None
 try:
  statuses={};q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
  for name in ('arm_controller','gripper_controller'):
   def cb(msg,key=name):statuses[key]=[s.status for s in msg.status_list]
   node.create_subscription(GoalStatusArray,f'/{name}/follow_joint_trajectory/_action/status',cb,q)
  end=time.monotonic()+10
  while time.monotonic()<end and len(statuses)<2:rclpy.spin_once(node,timeout_sec=.2)
  w.require(len(statuses)==2 and not any(s in (1,2,3) for values in statuses.values() for s in values),'Active or unverified controller goal')
  feedback=FeedbackMonitor(lambda _:None,lambda:'boundary',HERE/'feedback.jsonl');feedback.wait_initial();snap=feedback.snapshot();now=time.monotonic()
  w.require(all(now-snap.get(k,0)<1 for k in ('arm_stamp','joint_stamp','gripper_stamp')) and all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Feedback is stale or arm moving')
  scene=node.scene();arm,grip=w.OneCycle.joints(scene);w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002 and not scene.robot_state.attached_collision_objects,'Unsafe arm, gripper or attachment')
  controls=w.controller_states(node);w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
  def record(event):
   with (HERE/'boundary_readbacks.jsonl').open('a') as f:f.write(json.dumps({'wall_unix_s':time.time(),**event},default=str)+'\n');f.flush()
  b=Backend(node,GazeboNode());names=wait_for(lambda:b.gazebo_names(),lambda value:True,record=record)
  w.require({x for x in names if x.startswith('sorting_cylinder')}=={ID} and {x for x in b.moveit_names() if x.startswith('sorting_cylinder')}=={ID},'Cylinder identity inconsistent')
  s=w.SortingSampler(w.load()['baskets'])
  for _ in range(20):sample=s.draw()
  spec=replace(w.objects(w.load(),sample.x,sample.y,sample.color)[-1],name=ID)
  p=wait_for(lambda:b.verify_gazebo(spec),lambda value:value is not None,record=record);b.verify_moveit(spec,p)
  fixtures=[x for x in w.objects(w.load()) if not x.cylinder];poses=w.read_poses(b.gz,{x.name for x in fixtures});world={x.id:x for x in scene.world.collision_objects}
  for obj in fixtures:w.verify_pose(obj.name,poses[obj.name],obj.xyz,obj.yaw);w.verify_pose(obj.name,world[obj.name].pose,obj.xyz,obj.yaw)
  item=IdentityLedger(ROOT/'experiments/cylinder_sorting/2026-12-03_batch17c/ledger.json')._load()['instances'][ID];w.require(item['state']=='active' and not item.get('unresolved_spawn') and not item.get('unresolved_remove'),'Current identity unresolved')
  result={'safe':True,'wall_unix_s':time.time(),'pid':os.getpid(),'statuses':statuses,'memory':snapshot(),'rss_mib':next(int(x.split()[1])/1024 for x in Path('/proc/self/status').read_text().splitlines() if x.startswith('VmRSS:')),'threads':len(__import__('threading').enumerate()),'fds':len(list(Path('/proc/self/fd').iterdir())),'children':[x for x in processes() if x['ppid']==os.getpid()],'node_names':node.get_node_names(),'identity':ID,'saved_start_error_rad':float(max(abs(arm-w.c.reset.INITIAL)))}
  with (HERE/'boundaries.jsonl').open('a') as f:f.write(json.dumps(result)+'\n');f.flush();os.fsync(f.fileno())
  print(json.dumps(result),flush=True)
 finally:
  if feedback:feedback.close()
  node.destroy_node();rclpy.shutdown();watch.close()
if __name__=='__main__':main()
