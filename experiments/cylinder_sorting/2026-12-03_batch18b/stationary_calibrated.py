"""Bounded no-command stationary observation of the running robot."""
import json,sys,time,os
from collections import deque
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent;sys.path.insert(0,str(ROOT/'experiments/cylinder_sorting/2026-12-01_batch16'))
import rclpy,one_cycle as w
from guard_client import attach_active
from freshness import FeedbackMonitor,finite_slow
from memory_watch import MemoryWatch
samples=deque(maxlen=1000)
def arm(msg):
 values=dict(zip(msg.joint_names,msg.feedback.positions));samples.append((time.monotonic(),[values[n] for n in w.p.ARM]))
watch=MemoryWatch(HERE/('stationary'+os.environ.get('BATCH18B_CASE_SUFFIX','')+'.memory.jsonl'),lambda:'stationary observation',rss_ceiling_mib=512);watch.start();rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);node=w.PlanNode();node.memory_watch=watch;feed=FeedbackMonitor(arm,lambda:'stationary observation',HERE/('stationary_feedback'+os.environ.get('BATCH18B_CASE_SUFFIX','')+'.jsonl'))
try:
 guard=attach_active(ROOT,'provisional_actuators');w.require(w.read_profile(node)=='provisional_actuators','Wrong active runtime profile');feed.wait_initial();first=feed.snapshot();grip0=first['gripper_positions'];start=time.monotonic()
 while time.monotonic()-start<10.:
  watch.check();guard.check();snap=feed.snapshot();now=time.monotonic()
  w.require(all(now-snap.get(k,0)<=1 for k in ('arm_stamp','joint_stamp','gripper_stamp')),'Stale stationary feedback')
  w.require(all(finite_slow(snap.get(k)) for k in ('joint_velocity','command_velocity','measured_velocity')),'Unexpected arm motion during stationary observation')
  time.sleep(.1)
 w.require(len(samples)>10,'Insufficient feedback');arrays=np.asarray([s[1] for s in samples]);drift=float(np.max(np.abs(arrays-arrays[0])));grip=feed.snapshot()['gripper_positions'];grip_drift=max(abs(a-b) for a,b in zip(grip,grip0,strict=True));w.require(drift<=.002 and grip_drift<=.002,'Unexpected stationary joint drift')
 controls=w.controller_states(node);w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive');scene=node.scene();w.require(not scene.robot_state.attached_collision_objects,'Unexpected attached object')
 result={'duration_s':time.monotonic()-start,'arm_max_drift_rad':drift,'gripper_max_drift_rad':grip_drift,'samples':len(samples),'controllers':controls,'attached':[],'arm_end_rad':arrays[-1].tolist(),'gripper_end_rad':grip};(HERE/('stationary'+os.environ.get('BATCH18B_CASE_SUFFIX','')+'.json')).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
finally:feed.close();node.destroy_node();rclpy.shutdown();watch.close()
