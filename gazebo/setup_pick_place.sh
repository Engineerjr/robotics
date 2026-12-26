#!/usr/bin/env bash
set -e
mkdir -p ~/ned2_pick_place
cd ~/ned2_pick_place

cat > ned2_gazebo.urdf.xacro <<'EOF_FILE'
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="niryo_ned2">
  <xacro:arg name="controllers_file" default=""/>
  <xacro:include filename="$(find niryo_ned_description)/urdf/ned2/niryo_ned2_gripper1_n_camera.urdf.xacro"/>

  <ros2_control name="GazeboSystem" type="system">
    <hardware>
      <plugin>gz_ros2_control/GazeboSimSystem</plugin>
    </hardware>
    <xacro:macro name="arm_joint" params="n">
      <joint name="joint_${n}">
        <command_interface name="position"/>
        <state_interface name="position"/>
        <state_interface name="velocity"/>
      </joint>
    </xacro:macro>
    <xacro:arm_joint n="1"/>
    <xacro:arm_joint n="2"/>
    <xacro:arm_joint n="3"/>
    <xacro:arm_joint n="4"/>
    <xacro:arm_joint n="5"/>
    <xacro:arm_joint n="6"/>
    <joint name="joint_base_to_mors_1">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.01</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint_base_to_mors_2">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.01</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>

  <gazebo>
    <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
      <parameters>$(arg controllers_file)</parameters>
    </plugin>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>hand_link</parent_link>
      <child_model>cube1</child_model>
      <child_link>link</child_link>
      <attach_topic>/cube1/attach</attach_topic>
      <detach_topic>/cube1/detach</detach_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>hand_link</parent_link>
      <child_model>cube2</child_model>
      <child_link>link</child_link>
      <attach_topic>/cube2/attach</attach_topic>
      <detach_topic>/cube2/detach</detach_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>hand_link</parent_link>
      <child_model>cube3</child_model>
      <child_link>link</child_link>
      <attach_topic>/cube3/attach</attach_topic>
      <detach_topic>/cube3/detach</detach_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
  </gazebo>
</robot>
EOF_FILE

cat > controllers.yaml <<'EOF_FILE'
controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController
    gripper_controller:
      type: forward_command_controller/ForwardCommandController

arm_controller:
  ros__parameters:
    joints: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
    command_interfaces: [position]
    state_interfaces: [position, velocity]

gripper_controller:
  ros__parameters:
    joints: [joint_base_to_mors_1, joint_base_to_mors_2]
    interface_name: position
EOF_FILE

cat > pick_place.launch.py <<'EOF_FILE'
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
EOF_FILE

cat > pick_place.py <<'EOF_FILE'
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Empty, Float64MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint

HOME = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
OPEN, CLOSED = 0.01, 0.003

# (above, down) joint positions for each cube
PICK = [
    ([-0.485, -0.292, -0.61, 0.0, -0.668, -0.485], [-0.485, -0.637, -0.612, 0.0, -0.322, -0.485]),
    ([-0.395, -0.485, -0.316, 0.0, -0.77, -0.395], [-0.395, -0.768, -0.317, 0.0, -0.485, -0.395]),
    ([-0.611, -0.494, -0.3, 0.0, -0.776, -0.611], [-0.611, -0.775, -0.302, 0.0, -0.494, -0.611]),
]
PLACE = [
    ([0.491, -0.295, -0.607, 0.0, -0.67, 0.491], [0.491, -0.639, -0.608, 0.0, -0.324, 0.491]),
    ([0.4, -0.487, -0.312, 0.0, -0.772, 0.4], [0.4, -0.77, -0.314, 0.0, -0.487, 0.4]),
    ([0.615, -0.498, -0.295, 0.0, -0.778, 0.615], [0.615, -0.778, -0.296, 0.0, -0.497, 0.615]),
]


class PickPlace(Node):
    def __init__(self):
        super().__init__("pick_place")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        self.links = {(i, a): self.create_publisher(Empty, f"/cube{i}/{a}", 10)
                      for i in (1, 2, 3) for a in ("attach", "detach")}
        self.arm.wait_for_server()
        time.sleep(2)

    def move(self, positions, seconds=2):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [f"joint_{i}" for i in range(1, 7)]
        point = JointTrajectoryPoint(positions=positions)
        point.time_from_start.sec = seconds
        goal.trajectory.points = [point]
        sent = self.arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent)
        if not sent.result().accepted:
            raise RuntimeError("Movement rejected by arm_controller")
        rclpy.spin_until_future_complete(self, sent.result().get_result_async())

    def gripper(self, q):
        self.grip.publish(Float64MultiArray(data=[q, q]))
        time.sleep(1)

    def link(self, cube, action):
        self.links[(cube, action)].publish(Empty())
        time.sleep(0.5)

    def run(self):
        for i in (1, 2, 3):
            self.link(i, "detach")
        self.gripper(OPEN)
        for i, ((above, down), (p_above, p_down)) in enumerate(zip(PICK, PLACE), start=1):
            self.get_logger().info(f"Cube {i}")
            self.move(above)
            self.move(down)
            self.gripper(CLOSED)
            self.link(i, "attach")
            self.move(above)
            self.move(p_above, 3)
            self.move(p_down)
            self.link(i, "detach")
            self.gripper(OPEN)
            self.move(p_above)
        self.move(HOME, 3)


def main():
    rclpy.init()
    PickPlace().run()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
EOF_FILE

cat > make_table.py <<'EOF_FILE'
import os

import bpy

bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete()


def part(size, location):
    bpy.ops.mesh.primitive_cube_add(size=1, location=location)
    obj = bpy.context.object
    obj.scale = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bevel = obj.modifiers.new("bevel", "BEVEL")
    bevel.width = 0.006
    bevel.segments = 3


part((0.8, 0.8, 0.04), (0.15, 0, -0.02))
for x in (-0.21, 0.51):
    for y in (-0.36, 0.36):
        part((0.05, 0.05, 0.36), (x, y, -0.22))

out = os.path.expanduser("~/ned2_pick_place/table.stl")
bpy.ops.wm.stl_export(filepath=out, apply_modifiers=True)
print("Saved", out)
EOF_FILE

echo "Files created in ~/ned2_pick_place"
ls
