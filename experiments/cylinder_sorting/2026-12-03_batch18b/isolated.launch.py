"""One-joint, gravity-loaded Gazebo control test. Never spawns the robot."""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

HERE=Path(__file__).resolve().parent

def generate_launch_description():
    effort=float(os.environ.get('TEST_EFFORT', '0.1'))
    mass=float(os.environ.get('TEST_MASS', '1.0'))
    com='0 0 -0.1' if os.environ.get('TEST_COM_MODE') == 'hanging' else '0.1 0 0'
    urdf=f'''<robot name="isolated_actuator"><link name="world"/><link name="base"><inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link><joint name="fixed" type="fixed"><parent link="world"/><child link="base"/><origin xyz="0 0 1"/></joint><link name="arm"><inertial><origin xyz="{com}"/><mass value="{mass}"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.004" iyz="0" izz="0.004"/></inertial><visual><origin xyz="0.1 0 0"/><geometry><box size="0.2 0.02 0.02"/></geometry></visual></link><joint name="test_joint" type="revolute"><parent link="base"/><child link="arm"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" velocity="0.5" effort="{effort}"/></joint><ros2_control name="GazeboSimSystem" type="system"><hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware><joint name="test_joint"><command_interface name="position"/><state_interface name="position"/><state_interface name="velocity"/><state_interface name="effort"/></joint></ros2_control><gazebo><plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin"><parameters>{HERE / 'controllers.yaml'}</parameters></plugin></gazebo></robot>'''
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch'/'gz_sim.launch.py')),launch_arguments={'gz_args':'-s -r empty.sdf'}.items())
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':ParameterValue(urdf,value_type=str),'use_sim_time':True}])
    spawn=Node(package='ros_gz_sim',executable='create',arguments=['-world','empty','-name','isolated_actuator'],parameters=[{'string':ParameterValue(urdf,value_type=str)}])
    def spawner(name): return Node(package='controller_manager',executable='spawner',arguments=[name,'--controller-manager','/controller_manager','--param-file',str(HERE/'controllers.yaml'),'--controller-manager-timeout','30'])
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    return LaunchDescription([gazebo,rsp,bridge,TimerAction(period=3.0,actions=[spawn]),TimerAction(period=8.0,actions=[spawner('joint_state_broadcaster')]),TimerAction(period=10.0,actions=[spawner('test_controller')])])
