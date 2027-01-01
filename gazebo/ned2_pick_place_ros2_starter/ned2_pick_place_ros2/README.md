# ROS 2 + Gazebo Pick-and-Place Starter

This is an educational, Ned2-inspired 6-DOF manipulator starter package. It includes a
simplified arm, two-finger gripper, Gazebo Sim world, `gz_ros2_control` configuration,
ROS 2 controllers, and a Python joint-trajectory demo.

**Important:** this is not the official Niryo Ned2 CAD/URDF model. The geometry and
joint arrangement are simplified for learning. The demo uses illustrative joint-space
waypoints, not MoveIt, camera perception, or IK. Physical grasping requires contact and
friction tuning and is not guaranteed by this first milestone.

## Intended setup
Based on your previously mentioned Ubuntu 26.04 environment, this package targets
ROS 2 Lyrical with a compatible Gazebo Sim release. Verify package availability for
your exact installation; package names may change on a new ROS distribution.

## Install dependencies

```bash
sudo apt update
sudo apt install ros-lyrical-ros-gz ros-lyrical-ros2-control \
  ros-lyrical-ros2-controllers ros-lyrical-gz-ros2-control \
  ros-lyrical-xacro ros-lyrical-robot-state-publisher \
  ros-lyrical-rviz2 python3-colcon-common-extensions
```

If `ros-lyrical-gz-ros2-control` is unavailable, search for the `gz_ros2_control`
package built for your ROS/Gazebo pairing. Do not use `gazebo_ros2_control`, which
targets Gazebo Classic.

## Build

Extract the archive, then:

```bash
mkdir -p ~/ros2_ws/src
cp -r ned2_pick_place_ros2 ~/ros2_ws/src/ned2_pick_place
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Launch

```bash
ros2 launch ned2_pick_place simulation.launch.py
```

In a second terminal:

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ned2_pick_place pick_place
```

Inspect the system:

```bash
ros2 control list_controllers
ros2 topic echo /joint_states
ros2 action list
```

Expected controllers: `joint_state_broadcaster`, `arm_controller`,
`gripper_controller`.

## Included
- Simplified six-revolute-joint arm and two prismatic gripper fingers.
- Gazebo world containing ground, table, cube, and target platform.
- `gz_ros2_control` system declaration.
- Joint-state, trajectory, and gripper command controllers.
- Python action client that demonstrates a sequence of joint-space moves.

## Next milestones
1. Confirm the robot spawns and all controllers become active.
2. Tune joint limits, inertias, and gripper contact/friction.
3. Add MoveIt 2 configuration and collision-aware planning.
4. Add an RGB-D camera and object pose estimation.
5. Implement grasp-pose generation and inverse kinematics.
6. Validate grasping and placement in a bin.

## Troubleshooting
If the plugin fails, check that `gz_ros2_control` matches your Gazebo Sim version.
If spawners time out, check the Gazebo server log and whether
`/controller_manager` services exist. If the arm does not move, inspect controller
states and `/arm_controller/follow_joint_trajectory`.
