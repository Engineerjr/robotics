import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg = get_package_share_directory('ned2_pick_place')
    gz = get_package_share_directory('ros_gz_sim')
    world = os.path.join(pkg, 'worlds', 'pick_place.sdf')
    xacro_file = os.path.join(pkg, 'urdf', 'ned2_educational.urdf.xacro')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file]), value_type=str)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v 3 ', world]}.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'ned2_educational',
                   '-allow_renaming', 'true', '-x', '0', '-y', '0', '-z', '0.06'],
        output='screen')
    jsb = Node(package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'])
    arm = Node(package='controller_manager', executable='spawner',
        arguments=['arm_controller', '--controller-manager', '/controller_manager'])
    grip = Node(package='controller_manager', executable='spawner',
        arguments=['gripper_controller', '--controller-manager', '/controller_manager'])
    return LaunchDescription([
        gazebo, rsp, TimerAction(period=3.0, actions=[spawn]),
        TimerAction(period=8.0, actions=[jsb]),
        TimerAction(period=10.0, actions=[arm, grip])
    ])
