"""Run the approved Batch 3 and preserve the previous experiment artifacts."""
import csv
import inspect
import math
import time
from copy import deepcopy

from control_msgs.msg import JointTrajectoryControllerState
from rclpy.qos import qos_profile_sensor_data

from run import FIELDS, Sweep, require
from preview import HERE, held, np, p, rclpy, yaw_of

NOTE = ('held at 23.648 mm clearance, tool-cube distance 0.111 mm, '
        'stopped only by the 0.036 mm footprint overhang')


class Batch3(Sweep):
    @staticmethod
    def on_support(cube, support_xy):
        extent = abs(cube[:2, 3] - support_xy) + abs(cube[:2, :3]) @ (np.array(held.CUBE_SIZE) / 2)
        return np.all(extent <= np.asarray(held.SUPPORT_SIZE[:2]) / 2 + .002)

    def watch_footprint(self, message):
        # Check seated endpoints explicitly in ready() and after opening.
        return

    def measure(self):
        layout = held.read_gazebo_poses()
        support = held.pose_transform(layout[held.SUPPORT_ID])
        require(np.allclose(support, held.pose_transform(self.objects[held.SUPPORT_ID].pose),
                            atol=.0001), 'Support pose changed')
        return layout

    def check_seated(self, layout):
        require(abs(self.clearance(layout)) < .00015, 'Cube is not seated')
        support = held.pose_transform(layout[held.SUPPORT_ID])
        cube = held.pose_transform(layout[held.CUBE_ID])
        require(self.on_support(cube, support[:2, 3]),
                'Seated cube exceeded support footprint plus 2 mm')
        return layout

    def ready(self):
        return self.check_seated(super().ready())

    def stage(self, label, path, layout, *, gripper=False):
        state, measured = super().stage(label, path, layout, gripper=gripper)
        if label == 'release cube':
            self.check_seated(measured)
        return state, measured


def read_coupling(sweep):
    node = sweep.node
    samples = []
    sub = node.create_subscription(JointTrajectoryControllerState,
                                   '/gripper_controller/controller_state',
                                   samples.append, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 3
        while not samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_subscription(sub)
    for name in ('gripper_joint_1', 'gripper_joint_2', 'gripper_joint_3', 'gripper_joint_4'):
        joint = sweep.kin.model.find(f"joint[@name='{name}']")
        print('JOINT', name, 'mimic', joint.find('mimic') is not None, flush=True)
    if samples:
        state = samples[-1]
        print('GRIPPER', list(zip(state.joint_names, state.reference.positions,
                                  state.feedback.positions, state.error.positions)), flush=True)
        ref = dict(zip(state.joint_names, state.reference.positions))
        target = sweep.jaw(1 - abs(ref['gripper_joint_1']) / 1.14)
        print('FOURBAR MODEL', target, flush=True)
    else:
        print('GRIPPER controller state unavailable', flush=True)


def main():
    node = p.ResetPickStart('yaw_sweep_batch3')
    sweep = None
    original = p.plan_pick
    try:
        # Compile an isolated copy with the Batch 3 seated footprint tolerance.
        # All collision, interpolation, and lift checks remain the same.
        source = inspect.getsource(original)
        old = 'np.any(footprint > np.asarray(held.SUPPORT_SIZE[:2]) / 2)'
        require(source.count(old) == 1, 'Unexpected planner implementation')
        namespace = dict(p.__dict__)
        exec(compile(source.replace(old, old[:-1] + ' + .002)'),
                     '<batch3-private-pick>', 'exec'), namespace)

        def plan(*args, **kwargs):
            namespace['grasp_candidates'] = p.grasp_candidates
            return namespace['plan_pick'](*args, **kwargs)

        p.plan_pick = plan
        sweep = Batch3(node)
        read_coupling(sweep)
        with (HERE/'results.csv').open(newline='') as prior:
            rows = list(csv.DictReader(prior))
        for row in rows:
            if row['trial'] == 'B2.3':
                row['notes'] += '; ' + NOTE

        with (HERE/'batch3_results.csv').open('x', newline='') as file:
            writer = csv.DictWriter(file, FIELDS, lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
            file.flush()
            initial = sweep.measure()
            print('INITIAL CLEARANCE MM', sweep.clearance(initial)*1000, flush=True)
            require(.020 <= sweep.clearance(initial) <= .027, 'Unexpected initial held height')
            sweep.recover()
            print('INITIAL RECOVERY COMPLETE', flush=True)
            outcome = {}

            def trial(number, yaw, heading=None, *, run=True):
                row = dict(trial=f'B3.{number}', notes=f'target yaw {yaw:+g}°')
                if heading is not None:
                    row['notes'] += f'; requested heading {heading:+g}°'
                print('START', row, flush=True)
                try:
                    if run:
                        sweep.trial(row, yaw, heading)
                    else:
                        row['outcome'] = 'not run: predicted outside the window'
                    outcome[yaw] = row['outcome']
                except Exception as error:
                    row.setdefault('outcome', 'batch stopped')
                    row['notes'] += f'; batch stopped: {error}'
                    raise
                finally:
                    writer.writerow(row)
                    file.flush()
                    print('RESULT', row, flush=True)

            trial(1,-4)
            trial(2,-6)
            trial(3,0,-3)
            trial(4,-8,run=outcome[-6]=='pass')
            trial(5,2,-5,run=outcome[0]=='pass')
            trial(6,8,run=False)
            restored = sweep.restore_yaw(-2.5)
            print('RESTORED YAW', yaw_of(held.pose_transform(restored[held.CUBE_ID])), flush=True)
    finally:
        p.plan_pick = original
        if sweep is not None:
            sweep.transport.unsubscribe('/world/empty/pose/info')
        node.destroy_node()


if __name__ == '__main__':
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    try:
        main()
    finally:
        rclpy.shutdown()
