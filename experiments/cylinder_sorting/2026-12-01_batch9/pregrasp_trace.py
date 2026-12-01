"""Read arm state and controller reference at 10 Hz for 10 seconds."""
import csv
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from control_msgs.msg import JointTrajectoryControllerState

NAMES = tuple(f'joint_{n}' for n in range(1, 6))
OUT = Path(__file__).with_name('pregrasp_trace.csv')

class Trace(Node):
    def __init__(self):
        super().__init__('batch9_pregrasp_trace')
        self.joints = self.reference = None
        self.joint_time = self.reference_time = 0.
        self.create_subscription(JointState, '/joint_states', self.observe_joint, qos_profile_sensor_data)
        self.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', self.observe_controller, qos_profile_sensor_data)
    def observe_joint(self, msg):
        values = dict(zip(msg.name, msg.position))
        if all(n in values and math.isfinite(values[n]) for n in NAMES):
            self.joints = [float(values[n]) for n in NAMES]; self.joint_time = time.monotonic()
    def observe_controller(self, msg):
        values = dict(zip(msg.joint_names, msg.reference.positions))
        if all(n in values and math.isfinite(values[n]) for n in NAMES):
            self.reference = [float(values[n]) for n in NAMES]; self.reference_time = time.monotonic()

def main():
    rclpy.init(); node = Trace()
    try:
        deadline=time.monotonic()+10.
        while (node.joints is None or node.reference is None) and time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if node.joints is None or node.reference is None:
            raise RuntimeError('Missing complete joint or controller reference feedback.')
        rows=[]; start=time.monotonic(); next_sample=start
        while time.monotonic() < start+10.:
            rclpy.spin_once(node, timeout_sec=.02)
            now=time.monotonic()
            if now >= next_sample:
                rows.append([now-start, now-node.joint_time, now-node.reference_time, *node.joints, *node.reference])
                next_sample += .1
        with OUT.open('w',newline='') as f:
            writer=csv.writer(f,lineterminator='\n');writer.writerow(['elapsed_s','joint_age_s','reference_age_s',*[f'{n}_measured' for n in NAMES],*[f'{n}_reference' for n in NAMES]]);writer.writerows(rows)
        print(f'Saved {len(rows)} samples to {OUT}',flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__ == '__main__':
    main()
