"""Read live Gazebo and ROS status without writing to either scene."""

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/robot_arm_control'))
sys.path.insert(0, str(ROOT / 'experiments/yaw_sweep'))
from restore_scene import read_poses

CONTROLLERS = ('arm_controller', 'joint_state_broadcaster', 'gripper_controller')


def gazebo_models(transport):
    from gz.msgs.empty_pb2 import Empty
    from gz.msgs.scene_pb2 import Scene
    ok, result = transport.request('/world/empty/scene/info', Empty(), Empty, Scene, 4000)
    if not ok:
        raise RuntimeError('Gazebo world empty did not answer. Check the Gazebo server log.')
    return {model.name for model in result.model}


def controller_states(node):
    from controller_manager_msgs.srv import ListControllers
    response = node.call(ListControllers, '/controller_manager/list_controllers',
                         ListControllers.Request(), timeout=4.)
    return {item.name: item.state for item in response.controller}


def moveit_scene(node):
    scene = node.scene()
    if 'move_group' not in node.get_node_names():
        raise RuntimeError('MoveIt node /move_group is missing. Check the MoveIt log.')
    return scene


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('probe', choices=('gazebo', 'controllers', 'moveit', 'status'))
    args = parser.parse_args()
    if args.probe == 'gazebo':
        from gz.transport import Node
        gazebo_models(Node())
        print('Gazebo server is responding.')
        return
    import rclpy
    from robot_arm_control.reset_pick_start import INITIAL, ARM, GRIPPER, ResetPickStart
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = ResetPickStart('sorting_read_only_status')
    try:
        if args.probe == 'controllers':
            states = controller_states(node)
            pending = [f'{n}={states.get(n, "missing")}' for n in CONTROLLERS if states.get(n) != 'active']
            if pending:
                raise RuntimeError('Controllers are not active: ' + ', '.join(pending) +
                                   '. Check the robot/controller launch log.')
            print('All three controllers are active.')
            return
        if args.probe == 'moveit':
            moveit_scene(node)
            print('MoveIt node and planning-scene service are responding.')
            return
        from gz.transport import Node
        questions = []
        try:
            states = controller_states(node)
            print('Controllers', json.dumps(states, sort_keys=True))
        except (RuntimeError, TimeoutError) as exc:
            questions.append(f'Controller status unavailable: {exc}')
        try:
            scene = moveit_scene(node)
            joints = dict(zip(scene.robot_state.joint_state.name, scene.robot_state.joint_state.position))
            error = max(abs(joints[n]-q) for n, q in zip(ARM, INITIAL, strict=True))
            print(f'MoveIt is reachable. Maximum saved-start arm error {error:.6f} rad.')
            print('Gripper joints', json.dumps({n: joints[n] for n in GRIPPER}))
        except (RuntimeError, TimeoutError, KeyError) as exc:
            questions.append(f'MoveIt or its joint feedback is unavailable: {exc}')
        try:
            gz = Node()
            names = gazebo_models(gz) - {'ground_plane', 'robotic_arm', 'sun'}
            if names:
                poses = read_poses(gz, names)
                for name, p in sorted(poses.items()):
                    print(f'{name} XYZ {p.position.x:.6f} {p.position.y:.6f} {p.position.z:.6f} m, '
                          f'quaternion {p.orientation.x:.6f} {p.orientation.y:.6f} '
                          f'{p.orientation.z:.6f} {p.orientation.w:.6f}')
            else:
                print('Gazebo is reachable. There are no user-spawned objects.')
        except (RuntimeError, TimeoutError) as exc:
            questions.append(f'Gazebo object readback unavailable: {exc}')
        if questions:
            raise RuntimeError(' '.join(questions) + ' Check the matching process log, then run status.sh again.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, TimeoutError, OSError, ImportError) as error:
        print(f'Check failed: {error} Inspect the matching process log and run scripts/status.sh.', file=sys.stderr)
        sys.exit(1)
