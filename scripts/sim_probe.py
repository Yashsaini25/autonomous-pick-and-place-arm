"""Read live Gazebo and ROS status without writing to either scene."""

import argparse
import importlib.util
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/robot_arm_control'))
sys.path.insert(0, str(ROOT / 'experiments/yaw_sweep'))
from restore_scene import read_poses

CONTROLLERS = ('arm_controller', 'joint_state_broadcaster', 'gripper_controller')


def gazebo_models(transport):
    return {model.name for model in gazebo_scene(transport).model}


def gazebo_scene(transport, *, timeout_ms=4000):
    from gz.msgs.empty_pb2 import Empty
    from gz.msgs.scene_pb2 import Scene
    ok, result = transport.request('/world/empty/scene/info', Empty(), Empty, Scene, timeout_ms)
    if not ok:
        raise RuntimeError('Gazebo world empty did not answer. Check the Gazebo server log.')
    return result


def controller_states(node):
    from controller_manager_msgs.srv import ListControllers
    response = node.call(ListControllers, '/controller_manager/list_controllers',
                         ListControllers.Request(), timeout=4.)
    return {item.name: item.state for item in response.controller}


def moveit_scene(node):
    # A successful planning-scene service response proves MoveIt is reachable.
    # The separate graph cache can lag even after that service responds.
    return node.scene()


def robot_description_ready():
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    spec = importlib.util.spec_from_file_location(
        'split_robot_launch', ROOT / 'scripts/split_gazebo_robot.launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    _, expected, _ = launch.load_robot_launch().build_robot_descriptions()
    rclpy.init()
    node = rclpy.create_node('sorting_robot_description_probe')
    try:
        received = []
        node.create_subscription(
            String, '/robot_description', lambda msg: received.append(msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.monotonic() + 9
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            publishers = node.get_publishers_info_by_topic('/robot_description')
            if received and len(publishers) == 1 and publishers[0].node_name == 'robot_state_publisher':
                if received[-1] != expected:
                    raise RuntimeError('Published robot description differs from the expected startup model.')
                print('The robot state publisher supplied the expected latched robot description.')
                return
        raise TimeoutError('The expected robot description publisher did not become ready.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('probe', choices=('gazebo', 'gazebo-models', 'controllers', 'moveit', 'robot-description', 'status'))
    args = parser.parse_args()
    if args.probe == 'robot-description':
        robot_description_ready()
        return
    if args.probe in ('gazebo', 'gazebo-models'):
        from gz.transport import Node
        names = gazebo_models(Node())
        if args.probe == 'gazebo-models':
            print(json.dumps(sorted(names)))
        else:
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
        scene = None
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
            print('Arm joints', json.dumps({n: joints[n] for n in ARM}))
            print('Gripper joints', json.dumps({n: joints[n] for n in GRIPPER}))
            print('Attached objects', json.dumps([a.object.id for a in scene.robot_state.attached_collision_objects]))
        except (RuntimeError, TimeoutError, KeyError) as exc:
            questions.append(f'MoveIt or its joint feedback is unavailable: {exc}')
        try:
            gz = Node()
            models = {m.name: m for m in gazebo_scene(gz).model}
            names = set(models) - {'ground_plane', 'robotic_arm', 'sun'}
            cylinders = sorted(n for n in names if n == 'sorting_cylinder' or n.startswith('sorting_cylinder_'))
            scene_name = ('cylinder' if cylinders or 'sorting_pick_table' in names else
                          'cube' if 'pick_cube_01' in names else 'unknown or empty')
            print('Active scene:', scene_name)
            if len(cylinders)>1:
                questions.append('Multiple sorting cylinder instances are present')
            for cylinder_name in cylinders:
                print('Cylinder instance:', cylinder_name)
                visuals = [v for link in models[cylinder_name].link for v in link.visual]
                if visuals:
                    color = visuals[0].material.diffuse
                    rgb = (color.r, color.g, color.b)
                    palette = {'red': (.85,.10,.10), 'green': (.10,.80,.10), 'blue': (.10,.30,.90)}
                    match = min(palette, key=lambda c: sum((a-b)**2 for a,b in zip(rgb,palette[c])))
                    error_rgb = max(abs(a-b) for a,b in zip(rgb,palette[match]))
                    print('Cylinder colour:', match if error_rgb < .02 else 'unknown', 'RGB', rgb)
                else:
                    print('Cylinder colour: unavailable from Gazebo')
            poses = read_poses(gz, names) if names else {}
            if names:
                for name, p in sorted(poses.items()):
                    print(f'{name} XYZ {p.position.x:.6f} {p.position.y:.6f} {p.position.z:.6f} m, '
                          f'quaternion {p.orientation.x:.6f} {p.orientation.y:.6f} '
                          f'{p.orientation.z:.6f} {p.orientation.w:.6f}')
            else:
                print('Gazebo is reachable. There are no user-spawned objects.')
            world = {obj.id: obj for obj in scene.world.collision_objects} if scene else {}
            for name in sorted(names | (set(world) - {'ground_plane'})):
                if name not in poses or name not in world:
                    print(f'Gazebo/MoveIt {name}: missing from one scene')
                    questions.append(f'{name} missing from one scene')
                    continue
                a, b = poses[name], world[name].pose
                d = math.dist((a.position.x,a.position.y,a.position.z),
                              (b.position.x,b.position.y,b.position.z))
                dot = abs(sum(getattr(a.orientation,k)*getattr(b.orientation,k) for k in 'xyzw'))
                angle = 2*math.acos(min(1.,dot))
                print(f'Gazebo/MoveIt {name}: position difference {d*1000:.4f} mm, angle {angle:.6f} rad')
                if d > .0001 or angle > .002:
                    questions.append(f'{name} differs between Gazebo and MoveIt')
        except (RuntimeError, TimeoutError) as exc:
            questions.append(f'Gazebo object readback unavailable: {exc}')
        memory = next(int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()
                      if line.startswith('MemAvailable:'))
        print(f'Available memory: {memory/1024:.1f} MiB')
        if memory < 1572864:
            print('Warning: available memory is below 1.5 GiB.')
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
