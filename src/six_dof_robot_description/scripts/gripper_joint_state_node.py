#!/usr/bin/env python3
"""ROS 2 kinematic RViz PREVIEW driver. This does not actuate Gazebo physics.

ros2 topic pub --once /gripper_open_fraction std_msgs/msg/Float64 '{data: 0.0}'
ros2 topic pub --once /gripper_open_fraction std_msgs/msg/Float64 '{data: 1.0}'

Output: /joint_states for the six new gripper joints only.
Do not run alongside another broadcaster publishing the same gripper joints.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from gripper_fourbar import joint_positions

class Preview(Node):
    def __init__(self):
        super().__init__('fourbar_gripper_joint_state_preview')
        self.declare_parameter('initial_open_fraction',1.0)
        self.open_fraction=float(self.get_parameter('initial_open_fraction').value)
        self.publisher=self.create_publisher(JointState,'/joint_states',10)
        self.subscription=self.create_subscription(Float64,'/gripper_open_fraction',self.on_cmd,10)
        self.timer=self.create_timer(1/30,self.on_timer)
        self.get_logger().info('Gripper kinematic preview started; 1=open, 0=closed.')
    def on_cmd(self,msg):
        if 0.0<=msg.data<=1.0:self.open_fraction=float(msg.data)
        else:self.get_logger().warning('Expected open_fraction between 0 and 1')
    def on_timer(self):
        values=joint_positions(self.open_fraction)
        msg=JointState()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.name=list(values)
        msg.position=list(values.values())
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    n=Preview()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
