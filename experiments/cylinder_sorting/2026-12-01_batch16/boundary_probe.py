"""No-motion saved-start and active-goal preflight for runner recycling."""
import csv,gc,json,os,threading,time
from pathlib import Path
import rclpy
from action_msgs.srv import CancelGoal
from gz.transport import Node
import one_cycle as w
from freshness import FeedbackMonitor,finite_slow
from instance_backend import Backend
from identities import IdentityLedger

HERE=Path(__file__).parent

def main():
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
 node=w.PlanNode();feedback=None
 try:
  progress=json.loads((HERE/'progress.json').read_text());rows=list(csv.DictReader((HERE/'trials.csv').open()))
  sample=progress['next_sample']
  w.require(6<=sample<=21 and not progress.get('in_progress') and not progress.get('recovery_in_progress')
            and 0<=progress['automatic_recoveries']<=11,'Unexpected saved progress')
  w.require([int(x['trial']) for x in rows]==list(range(1,sample)) and rows[4]['outcome']=='ABORTED','Existing trials differ')
  scene=node.scene();arm,grip=w.OneCycle.joints(scene)
  w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,'Arm not home or gripper not open')
  w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
  controls=w.controller_states(node);w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
  backend=Backend(node,Node());gz=backend.gazebo_names();mi=backend.moveit_names()
  identity=progress.get('current_identity')
  cylinders={n for n in gz|mi if n.startswith('sorting_cylinder')}
  w.require(cylinders==({identity} if identity else set()),'Unexpected cylinder identity at boundary')
  if identity:
   state=IdentityLedger(HERE/'identities.json')._load()['instances'].get(identity,{})
   w.require(state.get('state')=='active' and not state.get('unresolved_spawn'),'Instance is not safely active')
   sampler=w.SortingSampler(w.load()['baskets'])
   for _ in range(sample):pick=sampler.draw()
   spec=__import__('dataclasses').replace(w.objects(w.load(),pick.x,pick.y,pick.color)[-1],name=identity)
   observed=backend.verify_gazebo(spec);backend.verify_moveit(spec,observed)
  fixed=[x for x in w.objects(w.load()) if not x.cylinder];poses=w.read_poses(backend.gz,{x.name for x in fixed});world={x.id:x for x in scene.world.collision_objects}
  for s in fixed:w.verify_pose(s.name,poses[s.name],s.xyz,s.yaw);w.verify_pose(s.name,world[s.name].pose,s.xyz,s.yaw)
  feedback=FeedbackMonitor(lambda _:None,lambda:'boundary',HERE/'boundary_feedback.jsonl');feedback.wait_initial()
  snap=feedback.snapshot();now=time.monotonic()
  w.require(all(now-snap.get(k,0)<=1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale feedback')
  w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Arm not stationary')
  goals={}
  for controller in ('arm_controller','gripper_controller'):
   response=node.call(CancelGoal,f'/{controller}/follow_joint_trajectory/_action/cancel_goal',CancelGoal.Request(),timeout=4.)
   goals[controller]={'return_code':response.return_code,'canceling':len(response.goals_canceling)}
   w.require(not response.goals_canceling,'Unexpected active goal was canceled; hold for review')
  gc.collect()
  diagnostics={'threads':len(threading.enumerate()),'fds':len(list(Path('/proc/self/fd').iterdir())),
               'tracked_objects':len(gc.get_objects()),
               'rss_mib':next(int(line.split()[1])/1024 for line in Path('/proc/self/status').read_text().splitlines() if line.startswith('VmRSS:'))}
  result={'safe':True,'progress':progress,'goal_checks':goals,'sample_count':len(rows),'diagnostics':diagnostics,
          'node_counts':{n:node.get_node_names().count(n) for n in ('move_group','controller_manager')}}
  w.require(all(count<=1 for count in result['node_counts'].values()),'Duplicate simulator nodes detected')
  with (HERE/'boundary_checks.jsonl').open('a') as stream:stream.write(json.dumps(result)+'\n');stream.flush()
  print(json.dumps(result,indent=2),flush=True)
 finally:
  if feedback:feedback.close()
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
