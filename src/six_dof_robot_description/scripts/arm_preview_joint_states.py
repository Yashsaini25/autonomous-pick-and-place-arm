#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ArmPreview(Node):
    def __init__(self):
        super().__init__('arm_preview_joint_states')

        self.publisher = self.create_publisher(
            JointState, '/joint_states', 10
        )

        self.joint_names = [
            'joint_1',
            'join_2',
            'joint_3',
            'joint_4',
            'joint_5'
        ]

        self.timer = self.create_timer(0.05, self.publish_states)

    def publish_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = [0.0] * len(self.joint_names)
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = ArmPreview()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
