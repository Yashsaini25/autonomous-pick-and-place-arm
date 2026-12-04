"""Plan the extra lift against a local scene with the measured cube attached."""

from copy import deepcopy
import hashlib
import math
import os
import tempfile
from pathlib import Path
import threading
from xml.etree import ElementTree as ET

import numpy as np
from geometry_msgs.msg import Pose
from moveit.core.collision_detection import CollisionRequest, CollisionResult
from moveit.core.planning_scene import PlanningScene
from moveit.core.robot_model import RobotModel
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from moveit_msgs.srv import GetPositionFK
from rclpy.duration import Duration
from rcl_interfaces.srv import GetParameters
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

if __package__:
    from .planning_ground import composed_pose
    from .validate_local_grasps import Kinematics, pose_transform
else:
    from planning_ground import composed_pose
    from validate_local_grasps import Kinematics, pose_transform


CUBE_ID = 'pick_cube_01'
SUPPORT_ID = 'pick_cube_support_01'
TOOL_LINK = 'grasp_contact'
EXTRA_LIFT = 0.020
SUPPORT_SIZE = (0.025, 0.025, 0.040)
CUBE_SIZE = (0.020, 0.020, 0.020)
RELEASE_HEIGHT = 0.005
SRC = Path(__file__).resolve().parents[2]


def read_gazebo_poses(tolerance=0.0002):
    """Return fresh, stable cube and support poses from the running simulation."""
    from gz.msgs.pose_v_pb2 import Pose_V
    from gz.transport import Node

    transport = Node()
    ready = threading.Event()
    samples = []

    def receive(message):
        positions = {}
        for item in message.pose:
            if item.name in (CUBE_ID, SUPPORT_ID):
                pose = Pose()
                pose.position.x = item.position.x
                pose.position.y = item.position.y
                pose.position.z = item.position.z
                pose.orientation.x = item.orientation.x
                pose.orientation.y = item.orientation.y
                pose.orientation.z = item.orientation.z
                pose.orientation.w = item.orientation.w
                positions[item.name] = pose
        if positions.keys() == {CUBE_ID, SUPPORT_ID} and not ready.is_set():
            stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
            samples.append((stamp, positions))
            if stamp - samples[0][0] >= 0.3:
                ready.set()

    transport.subscribe(Pose_V, '/world/empty/pose/info', receive)
    try:
        if not ready.wait(8.0):
            raise TimeoutError('Could not read fresh cube and support poses from Gazebo')
    finally:
        transport.unsubscribe('/world/empty/pose/info')
    last = samples[-1][1]
    center = pose_transform(last[CUBE_ID])[:3, 3]
    if max(np.linalg.norm(pose_transform(poses[CUBE_ID])[:3, 3] - center)
           for _, poses in samples) > tolerance:
        raise ValueError('The cube is still moving relative to the support')
    return last


def read_tool_pose(call, state):
    """Read the grasp frame in world coordinates through MoveIt FK."""
    request = GetPositionFK.Request()
    request.header.frame_id = 'world'
    request.robot_state = state
    request.fk_link_names = [TOOL_LINK]
    response = call(GetPositionFK, '/compute_fk', request)
    if response.error_code.val != 1 or len(response.pose_stamped) != 1:
        raise RuntimeError('Could not measure the grasp frame pose')
    return response.pose_stamped[0].pose


def load_models(call, state, model_cache=None):
    """Check the active model; reuse only its immutable collision model if supplied.

    Kinematics is rebuilt from the fresh state on every call.  Rechecking the
    descriptions before reuse prevents silently planning with a stale model.
    """
    urdf = SRC / 'six_dof_robot_description/urdf/robot_fourbar_moveit.urdf'
    srdf = SRC / 'six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
    request = GetParameters.Request()
    request.names = ['robot_description', 'robot_description_semantic']
    params = call(GetParameters, '/move_group/get_parameters', request)
    from robot_arm_control.mass_profile import apply as apply_mass_profile
    from robot_arm_control.actuator_profile import VELOCITIES, apply as apply_actuator_profile, apply_velocity
    descriptions=[];robot_xml=urdf.read_text()
    for index,(param, file) in enumerate(zip(params.values, (urdf, srdf), strict=True)):
        active=ET.canonicalize(param.string_value, strip_text=True)
        if index==0:
            baseline=ET.canonicalize(robot_xml,strip_text=True)
            accepted=[baseline]
            if active != baseline:
                realistic = apply_mass_profile(robot_xml,'realistic')
                calibrated = apply_actuator_profile(realistic,'provisional')
                variants = [realistic, *(apply_velocity(calibrated, profile) for profile in VELOCITIES)]
                generated_by_xml = {ET.canonicalize(value, strip_text=True):value for value in variants}
                accepted.extend(generated_by_xml)
        else:accepted=[ET.canonicalize(from_file=file,strip_text=True)]
        if active not in accepted:
            raise RuntimeError(f'Active MoveIt model differs from {file.name}')
        descriptions.append(active)
    fingerprint=hashlib.sha256('\0'.join(descriptions).encode()).hexdigest()
    robot_model=model_cache.get('model') if model_cache is not None and model_cache.get('fingerprint')==fingerprint else None
    if robot_model is None:
        model_path=urdf
        if descriptions[0] != ET.canonicalize(robot_xml,strip_text=True):
            # MoveIt RobotModel requires a file; use a private, content-addressed
            # generated variant rather than maintaining a second source URDF.
            model_path=Path(tempfile.gettempdir())/f'robot_mass_{fingerprint}.urdf'
            generated = generated_by_xml[descriptions[0]]
            if model_path.exists():
                if model_path.read_text()!=generated:raise RuntimeError('Generated robot model cache does not match its fingerprint')
            else:
                fd=os.open(model_path,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
                with os.fdopen(fd,'w') as stream:stream.write(generated)
        robot_model=RobotModel(str(model_path), str(srdf))
        if model_cache is not None:model_cache.update(model=robot_model,fingerprint=fingerprint)
    return robot_model, Kinematics(ET.fromstring(params.values[0].string_value), state)


def cube_clearance(cube_transform, support_pose):
    """Measure the lowest cube corner above the horizontal support."""
    cube_bottom = cube_transform[2, 3] - np.abs(cube_transform[2, :3]) @ (
        np.asarray(CUBE_SIZE) / 2)
    return float(cube_bottom - support_pose.position.z - SUPPORT_SIZE[2] / 2)


def _check_box(obj, dimensions):
    if (obj.header.frame_id != 'world' or len(obj.primitives) != 1 or
            obj.primitives[0].type != SolidPrimitive.BOX or
            tuple(obj.primitives[0].dimensions) != dimensions or
            len(obj.primitive_poses) != 1 or
            not np.allclose(pose_transform(obj.primitive_poses[0]), np.eye(4)) or
            obj.meshes or obj.planes):
        raise RuntimeError(f'Unexpected collision geometry for {obj.id}')


def plan_vertical_move(scene, model, kin, tool_pose, measured, distance):
    """Check and time a vertical move with the cube held above the support."""
    acm = scene.allowed_collision_matrix
    if (scene.robot_state.attached_collision_objects or
            scene.world.octomap.octomap.data or acm.default_entry_names or
            any(padding.padding != 0 for padding in scene.link_padding) or
            any(scale.scale != 1 for scale in scene.link_scale)):
        raise RuntimeError('The held cube move requires the validated pick scene')

    world = {obj.id: obj for obj in scene.world.collision_objects}
    cube = world[CUBE_ID]
    support = world[SUPPORT_ID]
    _check_box(cube, CUBE_SIZE)
    _check_box(support, SUPPORT_SIZE)
    actual_support = pose_transform(measured[SUPPORT_ID])
    if (not np.allclose(actual_support, pose_transform(support.pose), atol=0.0001)
            or not np.allclose(actual_support[:3, :3], np.eye(3), atol=1e-6)):
        raise RuntimeError('The Gazebo support differs from the planning scene')

    actual_cube = pose_transform(measured[CUBE_ID])
    tool = pose_transform(tool_pose)
    center = actual_cube[:3, 3]
    held_height = center[2] - actual_support[2, 3] - (SUPPORT_SIZE[2] + CUBE_SIZE[2]) / 2
    lift_bottom = held_height if distance > 0 else held_height + distance
    if (np.linalg.norm(center - tool[:3, 3]) > 0.0007 or
            abs(lift_bottom - RELEASE_HEIGHT) > 0.0015 or
            cube_clearance(actual_cube, measured[SUPPORT_ID]) < 0.0025):
        raise RuntimeError('The measured grasp does not match the expected cube height')

    relative = np.linalg.solve(tool, actual_cube)
    inverse_tool = Pose()
    inverse_tool.orientation.x = -tool_pose.orientation.x
    inverse_tool.orientation.y = -tool_pose.orientation.y
    inverse_tool.orientation.z = -tool_pose.orientation.z
    inverse_tool.orientation.w = tool_pose.orientation.w
    _, rotation = composed_pose(inverse_tool, measured[CUBE_ID])
    attached = AttachedCollisionObject()
    attached.link_name = TOOL_LINK
    attached.touch_links = ['finger_1', 'finger_2']
    attached.object = deepcopy(cube)
    attached.object.header.frame_id = TOOL_LINK
    attached.object.operation = CollisionObject.ADD
    pose = attached.object.pose
    pose.position.x, pose.position.y, pose.position.z = relative[:3, 3].tolist()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = rotation

    local = PlanningScene(model)
    for obj in world.values():
        if obj.id != CUBE_ID:
            local.apply_collision_object(deepcopy(obj))
    for row, name in enumerate(acm.entry_names):
        for other, allowed in zip(acm.entry_names, acm.entry_values[row].enabled):
            local.allowed_collision_matrix.set_entry(name, other, bool(allowed))

    state = deepcopy(scene.robot_state)
    state.attached_collision_objects = [attached]
    joint_state = state.joint_state
    indices = [joint_state.name.index(name) for name in kin.names]
    start_joints = np.array([joint_state.position[index] for index in indices])
    start, direction, _, _ = kin.fk(start_joints)
    if np.linalg.norm(start - tool[:3, 3]) > 1e-7:
        raise RuntimeError('Lift kinematics differ from active MoveIt FK')

    knots = [start_joints]
    for height in np.linspace(0, distance, math.ceil(abs(distance) / 0.0005) + 1)[1:]:
        target = start + [0, 0, height]
        joints = kin.solve(target, direction, knots[-1], 100)
        position, approach, _, _ = kin.fk(joints)
        if (np.linalg.norm(position - target) > 0.00015 or
                approach @ direction < math.cos(math.radians(2)) or
                np.max(np.abs(joints - knots[-1])) > 0.05):
            raise RuntimeError(f'Could not solve the vertical move at {height*1000:.1f} mm')
        knots.append(joints)

    trajectory = JointTrajectory(joint_names=kin.names)
    previous = start_joints
    direction_sign = math.copysign(1., distance)
    furthest = 0.
    minimum_clearance = math.inf
    request = CollisionRequest()
    for time in np.linspace(0, 18., 361):
        u = time / 18.
        progress = u**3 * (10 + u * (-15 + 6*u)) * (len(knots) - 1)
        index = min(int(progress), len(knots) - 2)
        joints = knots[index] + (progress - index) * (knots[index + 1] - knots[index])
        if np.max(np.abs(joints - previous)) / 0.05 > 0.07:
            raise RuntimeError('Held cube move exceeds the arm speed limit for this sequence')
        # The controller linearly interpolates trajectory points with positions only.
        for sample in ((previous + joints) / 2, joints):
            for index, value in zip(indices, sample):
                joint_state.position[index] = float(value)
            local.set_current_state(state)
            result = CollisionResult()
            local.check_collision(request, result)
            sample_tool = pose_transform(local.current_state.get_pose(TOOL_LINK))
            position = sample_tool[:3, 3]
            clearance = cube_clearance(sample_tool @ relative, measured[SUPPORT_ID])
            progress_z = direction_sign * (position[2] - start[2])
            if (result.collision or clearance < 0.0025 or
                    np.any(sample < kin.low - 1e-8) or
                    np.any(sample > kin.high + 1e-8) or
                    sample[1] > math.radians(42) + 1e-7 or
                    np.linalg.norm(position[:2] - start[:2]) > 0.0002 or
                    progress_z < furthest - 0.000005):
                raise RuntimeError(f'Held cube move failed verification at {time:.2f} s')
            furthest = max(furthest, progress_z)
            minimum_clearance = min(minimum_clearance, clearance)
        trajectory.points.append(JointTrajectoryPoint(
            positions=joints.tolist(),
            time_from_start=Duration(nanoseconds=round(time * 1e9)).to_msg()))
        previous = joints
    return trajectory, minimum_clearance
