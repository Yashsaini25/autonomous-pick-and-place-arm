"""Sample idle arm and gripper positions from /joint_states without commands."""

import csv
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM = tuple(f'joint_{index}' for index in range(1, 6))
GRIPPER = ('gripper_joint_1', 'gripper_joint_2', 'gripper_joint_3',
           'gripper_joint_4', 'gripper_guide_left_joint', 'gripper_guide_right_joint')
JOINTS = ARM + GRIPPER
DURATION_S = 60.
PERIOD_S = .1
OUTPUT = Path(__file__).with_name('idle_joint_trace.csv')


class Sampler(Node):
    def __init__(self):
        super().__init__('batch5_idle_joint_sampler')
        self.latest = None
        self.received = None
        self.rows = []
        self.subscription = self.create_subscription(JointState, '/joint_states', self.receive, 10)
        self.timer = None
        self.started = None

    def receive(self, message):
        values = dict(zip(message.name, message.position))
        if all(name in values and math.isfinite(values[name]) for name in JOINTS):
            self.latest = {name: float(values[name]) for name in JOINTS}
            self.received = time.monotonic()

    def sample(self):
        now = time.monotonic()
        if self.latest is None or self.received is None:
            return
        self.rows.append({'elapsed_s': now-self.started,
                          'message_age_s': now-self.received,
                          **self.latest})


def main():
    rclpy.init()
    node = Sampler()
    try:
        deadline = time.monotonic()+15.
        while node.latest is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if node.latest is None:
            raise RuntimeError('No complete arm and gripper /joint_states received within 15 seconds.')
        node.started = time.monotonic()
        node.timer = node.create_timer(PERIOD_S, node.sample)
        end = node.started+DURATION_S
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        if len(node.rows) < 590:
            raise RuntimeError(f'Only {len(node.rows)} of 600 expected samples were recorded.')
        fields = ('elapsed_s', 'message_age_s', *JOINTS)
        with OUTPUT.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fields)
            writer.writeheader()
            writer.writerows(node.rows)
        baseline = node.rows[0]
        report = {}
        for joint in JOINTS:
            values = [row[joint] for row in node.rows]
            report[joint] = {
                'baseline_rad': baseline[joint],
                'minimum_rad': min(values),
                'maximum_rad': max(values),
                'max_excursion_from_first_sample_rad': max(abs(v-baseline[joint]) for v in values),
                'peak_to_peak_rad': max(values)-min(values),
                'exceeds_0_0001_rad': max(abs(v-baseline[joint]) for v in values) > .0001,
            }
        print(json.dumps({'duration_s': DURATION_S, 'rate_hz': 1/PERIOD_S,
                          'samples': len(node.rows),
                          'max_message_age_s': max(row['message_age_s'] for row in node.rows),
                          'csv': str(OUTPUT), 'joints': report}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
