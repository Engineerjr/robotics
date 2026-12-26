import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.realpath(__file__))


def spawner(name):
    return Node(package="controller_manager", executable="spawner", arguments=[name], output="screen")


def generate_launch_description():
    share = get_package_share_directory("niryo_ned_description")
    xacro_file = os.path.join(HERE, "ned2_gazebo.urdf.xacro")
    controllers = os.path.join(HERE, "controllers.yaml")

    description = ParameterValue(
        Command(["xacro ", xacro_file, " controllers_file:=", controllers]), value_type=str
    )

    # Lets Gazebo find the robot meshes
    meshes = AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(share))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": description, "use_sim_time": True}],
    )

    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "ned2"],
        output="screen",
    )

    joint_states = spawner("joint_state_broadcaster")
    arm = spawner("arm_controller")

    return LaunchDescription([
        meshes,
        gazebo,
        clock,
        state_publisher,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[joint_states])),
        RegisterEventHandler(OnProcessExit(target_action=joint_states, on_exit=[arm])),
    ])
