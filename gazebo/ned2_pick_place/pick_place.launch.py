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


CUBES = [("cube1", 0.22, -0.12, "1 0 0"), ("cube2", 0.28, -0.12, "0 0.7 0"), ("cube3", 0.25, -0.18, "0 0.2 1")]


def box(name, size, xyz, rgb, collide=True):
    geom = f"<geometry><box><size>{size}</size></box></geometry>"
    col = f'<collision name="{name}_c">{geom}</collision>' if collide else ""
    mat = f"<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>"
    return f'{col}<visual name="{name}_v"><pose>0 0 0 0 0 0</pose>{geom}{mat}</visual>', xyz


def static(name, size, xyz, rgb, collide=True):
    body, (x, y, z) = box(name, size, xyz, rgb, collide)
    return f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="link">{body}</link></model>'


def write_world():
    wood = "0.55 0.35 0.18"
    mesh = os.path.join(HERE, "table.stl")
    parts = []
    # Table top (surface at z = 0) and four legs
    shapes = [("top", "0.8 0.8 0.04", (0.15, 0, -0.02))]
    for i, (x, y) in enumerate([(-0.21, -0.36), (-0.21, 0.36), (0.51, -0.36), (0.51, 0.36)]):
        shapes.append((f"leg{i}", "0.05 0.05 0.36", (x, y, -0.22)))
    use_mesh = os.path.exists(mesh)
    for name, size, xyz in shapes:
        model = static(name, size, xyz, wood)
        if use_mesh:  # keep only the collision, the Blender mesh is drawn instead
            model = model[:model.index("<visual")] + model[model.index("</visual>") + 9:]
        parts.append(model)
    if use_mesh:
        parts.append(f'<model name="table_mesh"><static>true</static><link name="link"><visual name="v">'
                     f'<geometry><mesh><uri>file://{mesh}</uri></mesh></geometry>'
                     f'<material><ambient>{wood} 1</ambient><diffuse>{wood} 1</diffuse></material>'
                     f'</visual></link></model>')
    parts.append(static("floor", "4 4 0.02", (0, 0, -0.41), "0.6 0.6 0.6"))
    parts.append(static("place_zone", "0.14 0.14 0.001", (0.25, 0.14, 0.0005), "0.9 0.8 0.1", False))
    for name, x, y, rgb in CUBES:
        body, _ = box(name, "0.025 0.025 0.025", None, rgb)
        inertia = "<inertial><mass>0.02</mass><inertia><ixx>2.1e-6</ixx><iyy>2.1e-6</iyy><izz>2.1e-6</izz></inertia></inertial>"
        parts.append(f'<model name="{name}"><pose>{x} {y} 0.0125 0 0 0</pose><link name="link">{inertia}{body}</link></model>')
    path = os.path.join(HERE, "world.sdf")
    with open(path, "w") as f:
        f.write('<?xml version="1.0"?><sdf version="1.9"><world name="pick_place">'
                '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
                '<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>'
                '<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>'
                '<light type="directional" name="sun"><pose>0 0 3 0 0 0</pose><direction>-0.4 0.2 -0.9</direction></light>'
                + "".join(parts) + "</world></sdf>")
    return path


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
        launch_arguments={"gz_args": f"-r {write_world()}"}.items(),
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": description, "use_sim_time": True}],
    )

    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
        + [f"/{c[0]}/{a}@std_msgs/msg/Empty]gz.msgs.Empty" for c in CUBES for a in ("attach", "detach")],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "ned2"],
        output="screen",
    )

    joint_states = spawner("joint_state_broadcaster")
    arm = spawner("arm_controller")
    gripper = spawner("gripper_controller")

    return LaunchDescription([
        meshes,
        gazebo,
        clock,
        state_publisher,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[joint_states])),
        RegisterEventHandler(OnProcessExit(target_action=joint_states, on_exit=[arm])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[gripper])),
    ])
