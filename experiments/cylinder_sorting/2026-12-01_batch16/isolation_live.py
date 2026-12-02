"""Stationary no-motion production spawn/remove and legacy-name isolation check."""
import json,time
from pathlib import Path
import rclpy
from gz.transport import Node
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.entity_pb2 import Entity
import one_cycle as w
from identities import IdentityLedger
from instance_reset import InstanceReset
from instance_backend import Backend
from freshness import FeedbackMonitor,finite_slow

HERE=Path(__file__).parent
OUT=HERE/'identity_isolation_live.json'
def main():
 if OUT.exists():raise RuntimeError('Refusing to overwrite isolation evidence')
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
 node=w.PlanNode();gz=Node();events=[];name=None;feedback=None
 try:
  scene=node.scene();arm,grip=w.OneCycle.joints(scene)
  w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,'Arm must be home and gripper open')
  w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
  states=w.controller_states(node);w.require(all(states.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
  feedback=FeedbackMonitor(lambda message:None,lambda:'identity isolation',HERE/'isolation_feedback.jsonl')
  feedback.wait_initial();sample=feedback.snapshot();now=time.monotonic()
  w.require(all(now-sample.get(k,0.)<=1. for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale preflight feedback')
  w.require(all(finite_slow(sample.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),
            'Arm is not verified stationary')
  fixed=[s for s in w.objects(w.load()) if not s.cylinder]
  poses=w.read_poses(gz,{s.name for s in fixed});world={x.id:x for x in scene.world.collision_objects}
  for s in fixed:w.verify_pose(s.name,poses[s.name],s.xyz,s.yaw);w.verify_pose(s.name,world[s.name].pose,s.xyz,s.yaw)
  backend=Backend(node,gz);ledger=IdentityLedger(HERE/'isolation_ledger.json')
  manager=InstanceReset(backend,ledger,events.append)
  spec=w.objects(w.load())[-1]
  name=manager.spawn(spec,6)
  # One bounded, controlled request for the already-absent legacy name.
  ok,reply=gz.request(f'{w.WORLD}/remove',Entity(name='sorting_cylinder',type=Entity.MODEL),Entity,Boolean,5000)
  events.append({'operation':'legacy_remove_probe','response_received':bool(ok),'response_value':bool(reply.data) if ok else None})
  w.require(ok,'Legacy isolation request unconfirmed; hold without another removal')
  w.require(name in backend.gazebo_names(),'Distinct instance disappeared after legacy-name removal')
  backend.verify_gazebo(__import__('dataclasses').replace(spec,name=name))
  backend.verify_moveit(__import__('dataclasses').replace(spec,name=name),backend.verify_gazebo(__import__('dataclasses').replace(spec,name=name)))
  manager.remove(name)
  w.require(name not in backend.gazebo_names() and name not in backend.moveit_names(),'Test identity remains')
  result={'success':True,'instance':name,'events':events,'arm_saved_start_error_rad':float(max(abs(arm-w.c.reset.INITIAL)))}
  OUT.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2),flush=True)
 finally:
  if feedback:feedback.close()
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
