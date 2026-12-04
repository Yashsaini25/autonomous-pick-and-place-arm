"""Independent candidate production safety supervisor; startup gate remains closed.

A dedicated process must own this node; never spin it on the planning executor.
The supervisor deliberately does not clear a prior latch or unpause Gazebo.
"""
import json,math,os,threading,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from control_msgs.msg import JointTrajectoryControllerState
from action_msgs.srv import CancelGoal
from gz.transport import Node as GzNode
from emergency_stop import FaultLatch,PauseVerifier,discover_world
from effort_monitor import EffortPolicy,NAMES
from managed_shutdown import shutdown_manifest
from command_interlock import CommandInterlock
from runtime_profile import VELOCITIES,classify,verify_gazebo
from rcl_interfaces.srv import GetParameters

class ProductionGuard:
 def __init__(self,manifest,directory,*,log_period=.2):
  self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
  self.latch_path=self.directory/'emergency_latch.json';self.ready_path=self.directory/'guard_ready.json';self.events=self.directory/'guard_events.jsonl';self.pending_path=self.directory/'fault_pending';self.pending_event=threading.Event()
  if self.latch_path.exists() or self.pending_path.exists() or self.ready_path.exists():raise RuntimeError('Existing guard state requires manual review')
  self.manifest=Path(manifest);self.interlock=CommandInterlock(directory);self.lock=threading.Lock();self.data={};self.policy=EffortPolicy();self.log_period=log_period;self.last_log=0.;self.last_heartbeat=0.;self.last_memory=0.;self.stop=threading.Event();self.ready=False
  self.node=Node('batch18b_production_guard')
  client=self.node.create_client(GetParameters,'/move_group/get_parameters')
  if not client.wait_for_service(timeout_sec=5.):raise RuntimeError('Active MoveIt description unavailable')
  request=GetParameters.Request();request.names=['robot_description'];future=client.call_async(request);rclpy.spin_until_future_complete(self.node,future,timeout_sec=5.)
  if not future.done() or future.result() is None:raise RuntimeError('Active MoveIt description query failed')
  xml=future.result().values[0].string_value;self.profile=classify(xml);self.node.destroy_client(client)
  if self.profile in VELOCITIES:self.profile='provisional_actuators'
  self.gz=GzNode();verify_gazebo(xml,self.gz)
  if self.profile not in ('realistic_mass_only','provisional_actuators'):raise RuntimeError('Guard only supports approved realistic profiles')
  self.node.create_subscription(JointState,'/joint_states',self.joints,qos_profile_sensor_data);self.node.create_subscription(JointTrajectoryControllerState,'/arm_controller/controller_state',self.arm,qos_profile_sensor_data)
  self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
  self.world=discover_world(self.gz);self.pause=PauseVerifier(self.gz,self.world)
  self.fault=FaultLatch(self.pause,self.cancel,lambda:shutdown_manifest(self.manifest),self.record)
 def record(self,event):
  data={'wall_unix_s':time.time(),**event}
  if event.get('event')=='fault_latched':
   try:self.pending_path.touch(exist_ok=False)
   finally:self.pending_event.set()
  with self.lock:
   with self.events.open('a') as f:f.write(json.dumps(data,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
   if event.get('event')=='fault_latched':
    # Persistent latch is published before the stop threads start.
    with self.interlock.locked(timeout=6.):
     tmp=self.latch_path.with_suffix('.tmp');tmp.write_text(json.dumps(data)+'\n');os.replace(tmp,self.latch_path)
 def arm(self,msg):
  try:
   if set(msg.joint_names)!=set(NAMES):raise ValueError('Unexpected arm names')
   def ordered(v):
    d=dict(zip(msg.joint_names,v,strict=True));out=[float(d[n]) for n in NAMES]
    if not all(map(math.isfinite,out)):raise ValueError('Nonfinite controller values')
    return out
   with self.lock:self.data.update(arm_stamp=time.monotonic(),command_position=ordered(msg.reference.positions),command_velocity=ordered(msg.reference.velocities),tracking_error=ordered(msg.error.positions),arm_sim_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
  except Exception as exc:self.fault.trigger('invalid arm feedback: '+str(exc))
 def joints(self,msg):
  if os.environ.get('BATCH18B_TEST_INJECTION')=='1' and (self.directory/'test_drop_joint_feedback').exists():return
  try:
   def ordered(v):
    d=dict(zip(msg.name,v,strict=True));out=[float(d[n]) for n in NAMES]
    if not all(map(math.isfinite,out)):raise ValueError('Nonfinite joint state')
    return out
   wrench=ordered(msg.effort) if self.profile=='provisional_actuators' else [0.]*5
   with self.lock:self.data.update(joint_stamp=time.monotonic(),position=ordered(msg.position),velocity=ordered(msg.velocity),wrench=wrench,wrench_available=(self.profile=='provisional_actuators'),joint_sim_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
  except Exception as exc:self.fault.trigger('invalid projected-wrench feedback: '+str(exc))
 def cancel(self):
  if os.environ.get('BATCH18B_TEST_INJECTION')=='1' and os.environ.get('BATCH18B_TEST_DELAY_CANCEL')=='1':time.sleep(5.)
  self.pending_event.wait(timeout=1.)
  with self.interlock.locked(timeout=6.):
   return self._cancel_after_admission()
 def _cancel_after_admission(self):
  # Separate ROS node and executor: cancellation cannot delay the pause thread.
  n=Node('batch18b_emergency_cancel');results={}
  try:
   for controller in ('arm_controller','gripper_controller'):
    client=n.create_client(CancelGoal,'/'+controller+'/follow_joint_trajectory/_action/cancel_goal')
    if not client.wait_for_service(timeout_sec=.5):results[controller]='unavailable';continue
    future=client.call_async(CancelGoal.Request());rclpy.spin_until_future_complete(n,future,timeout_sec=1.)
    results[controller]=None if not future.done() or future.result() is None else {'return_code':int(future.result().return_code),'goals_canceling':len(future.result().goals_canceling)}
   return results
  finally:n.destroy_node()
 def poll(self):
  if os.environ.get('BATCH18B_TEST_INJECTION')=='1' and (self.directory/'test_inject_fault').exists():
   self.fault.trigger('test-only injected stale feedback during active trajectory')
  now=time.monotonic()
  with self.lock:data=dict(self.data)
  if not self.ready and not all(k in data for k in ('arm_stamp','joint_stamp')):return
  result=self.policy.evaluate(now,data)
  if not self.ready and result.get('stop') is None:
   self.ready=True;self.ready_path.write_text(json.dumps({'pid':os.getpid(),'wall_monotonic_s':now,'world':self.world,'profile':self.profile})+'\n')
  if now-self.last_log>=self.log_period and all(k in data for k in ('arm_stamp','joint_stamp')):
   self.record({'event':'arm_observation','sample':data,'policy':result});self.last_log=now
  if result.get('stop'):
   details=result.get('suspected',[])
   reason=result['stop']
   if details:reason+=': '+', '.join(f"{x['joint']}={x['wrench']:.6f} N m for {x['duration_s']:.3f} s" for x in details)
   self.fault.trigger(reason)
   self.record({'event':'guard_fault_sample','sample':data,'policy':result})
  if result.get('new_observations'):
   self.record({'event':'near_limit_reaction_observation','sample':data,'policy':result})
  if self.ready and self.fault.reason is None and now-self.last_heartbeat>=.2:
   tmp=self.directory/'guard_heartbeat.tmp';tmp.write_text(json.dumps({'pid':os.getpid(),'wall_monotonic_s':now})+'\n');os.replace(tmp,self.directory/'guard_heartbeat.json');self.last_heartbeat=now
 def memory_loop(self):
  while not self.stop.is_set():
   try:
    mem={line.split()[0].rstrip(':'):int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith(('MemAvailable:','SwapTotal:','SwapFree:'))}
    self.record({'event':'memory','available_kib':mem['MemAvailable'],'swap_used_kib':mem['SwapTotal']-mem['SwapFree']})
    if mem['MemAvailable']<1048576:self.fault.trigger('available memory below 1 GiB')
    elif mem['MemAvailable']<1572864:self.record({'event':'memory_warning','available_kib':mem['MemAvailable']})
   except Exception as exc:self.fault.trigger('memory monitoring failed: '+str(exc))
   self.stop.wait(1.)
 def run(self,initial_timeout=15.):
  deadline=time.monotonic()+initial_timeout
  self.memory_thread=threading.Thread(target=self.memory_loop,name='guard-memory',daemon=True);self.memory_thread.start()
  while not self.stop.is_set():
   self.executor.spin_once(timeout_sec=.05);self.poll()
   if not self.ready and time.monotonic()>deadline:self.fault.trigger('initial arm and effort feedback unavailable')
   if self.fault.reason is not None:
    self.fault.done.wait(20.);self.fault.cancel_done.wait(8.);return False
  return True
 def close(self):
  self.stop.set()
  if hasattr(self,'memory_thread'):self.memory_thread.join(timeout=2.)
  self.executor.shutdown(timeout_sec=2.);self.executor.remove_node(self.node);self.node.destroy_node();self.pause.close()

if __name__=='__main__':
 import argparse
 parser=argparse.ArgumentParser();parser.add_argument('--manifest',required=True);parser.add_argument('--directory',required=True);args=parser.parse_args()
 rclpy.init();guard=None
 try:
  guard=ProductionGuard(args.manifest,args.directory)
  raise SystemExit(0 if guard.run() else 2)
 finally:
  if guard is not None:guard.close()
  rclpy.shutdown()
