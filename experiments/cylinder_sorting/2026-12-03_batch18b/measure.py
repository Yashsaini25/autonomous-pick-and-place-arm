"""Bounded isolated test; records raw state and controller-reported references."""
import json,os,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from control_msgs.msg import JointTrajectoryControllerState
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint

class Probe(Node):
 def __init__(self):
  super().__init__('batch18b_probe'); self.rows=[]; self.ref=None
  self.create_subscription(JointState,'/joint_states',self.state,50)
  self.create_subscription(JointTrajectoryControllerState,'/test_controller/controller_state',self.reference,50)
  self.pub=self.create_publisher(JointTrajectory,'/test_controller/joint_trajectory',10)
 def reference(self,m):
  self.ref={'position':list(m.reference.positions),'velocity':list(m.reference.velocities),'effort':list(m.reference.effort),'feedback_position':list(m.feedback.positions),'feedback_velocity':list(m.feedback.velocities),'error_position':list(m.error.positions),'sim_sec':m.header.stamp.sec+m.header.stamp.nanosec*1e-9}
 def state(self,m):
  if 'test_joint' not in m.name:return
  i=m.name.index('test_joint'); self.rows.append({'wall':time.time(),'sim_sec':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'position':m.position[i],'velocity':m.velocity[i] if len(m.velocity)>i else None,'reaction_effort_state':m.effort[i] if len(m.effort)>i else None,'reference':self.ref})

def run():
 rclpy.init(); n=Probe(); deadline=time.monotonic()+12
 while len(n.rows)<20 and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.1)
 if len(n.rows)<20: raise RuntimeError('No fresh joint feedback')
 cmd=JointTrajectory(); cmd.joint_names=['test_joint']; p=JointTrajectoryPoint(); target=float(os.environ.get('TEST_TARGET','-0.3')); duration=float(os.environ.get('TEST_DURATION','3')); p.positions=[target]; p.time_from_start.sec=int(duration); p.time_from_start.nanosec=int((duration-int(duration))*1e9); cmd.points=[p]; n.pub.publish(cmd)
 end=time.monotonic()+7
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 data={'mass_kg':float(os.environ['TEST_MASS']),'effort_limit_nm':float(os.environ['TEST_EFFORT']),'max_gravity_torque_nm':float(os.environ['TEST_MASS'])*9.81*.1,'com_mode':os.environ.get('TEST_COM_MODE','horizontal'),'command_target_rad':target,'trajectory_duration_s':duration,'rows':n.rows}
 Path(os.environ['TEST_OUTPUT']).write_text(json.dumps(data,indent=2)); n.destroy_node();rclpy.shutdown()
if __name__=='__main__':run()
