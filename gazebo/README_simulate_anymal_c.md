# ANYmal C in Gazebo (ROS 2 Lyrical)

Spawn the ANYmal C robot in Gazebo Jetty, stand it up and change its pose with `ros2_control`.

The robot model comes from [ANYbotics/anymal_c_simple_description](https://github.com/ANYbotics/anymal_c_simple_description), which is a ROS 1 package made for RViz. The `anymal_c_gazebo` package adds what Gazebo needs without editing that repository.

## Requirements

- Ubuntu 26.04
- ROS 2 Lyrical ([installation guide](https://docs.ros.org/en/lyrical/Installation.html))
- `anymal_c_gazebo_lyrical.zip`, saved in `~/Downloads`

## Step 1: Install the dependencies

```bash
sudo apt update
sudo apt install git unzip python3-colcon-common-extensions \
  ros-lyrical-ros-gz ros-lyrical-gz-ros2-control \
  ros-lyrical-ros2-controllers ros-lyrical-ros2controlcli
```

## Step 2: Create a workspace and get the files

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/ANYbotics/anymal_c_simple_description.git
touch anymal_c_simple_description/COLCON_IGNORE
unzip ~/Downloads/anymal_c_gazebo_lyrical.zip
```

`COLCON_IGNORE` stops `colcon` from trying to build the ROS 1 package.

The two folders must sit side by side:

```text
ros2_ws/src/
├── anymal_c_gazebo/
└── anymal_c_simple_description/
```

## Step 3: Build

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build
source install/setup.bash
```

## Step 4: Start the simulation

```bash
ros2 launch anymal_c_gazebo gazebo.launch.py
```

Gazebo should open with the robot standing on the ground plane.

To run without the window:

```bash
ros2 launch anymal_c_gazebo gazebo.launch.py headless:=true
```

## Step 5: Check the controllers

Open a second terminal:

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 control list_controllers
```

`joint_state_broadcaster` and `leg_controller` should both be `active`.

To see the live joint angles:

```bash
ros2 topic echo /joint_states
```

## Step 6: Move the robot

Crouch:

```bash
ros2 topic pub --once /leg_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [LF_HAA, LF_HFE, LF_KFE, RF_HAA, RF_HFE, RF_KFE, LH_HAA, LH_HFE, LH_KFE, RH_HAA, RH_HFE, RH_KFE], points: [{positions: [0, 0.7, -1.4, 0, 0.7, -1.4, 0, -0.7, 1.4, 0, -0.7, 1.4], time_from_start: {sec: 2}}]}"
```

Stand:

```bash
ros2 topic pub --once /leg_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [LF_HAA, LF_HFE, LF_KFE, RF_HAA, RF_HFE, RF_KFE, LH_HAA, LH_HFE, LH_KFE, RH_HAA, RH_HFE, RH_KFE], points: [{positions: [0, 0.4, -0.8, 0, 0.4, -0.8, 0, -0.4, 0.8, 0, -0.4, 0.8], time_from_start: {sec: 2}}]}"
```

Joint names follow this pattern:

| Part | Meaning |
|---|---|
| `LF`, `RF`, `LH`, `RH` | Left front, right front, left hind, right hind |
| `HAA` | Hip abduction/adduction (leg swings sideways) |
| `HFE` | Hip flexion/extension (thigh swings forward or back) |
| `KFE` | Knee flexion/extension |

Angles are in radians.

## Step 7: Stop

Press `Ctrl+C` in the launch terminal. If Gazebo keeps running in the background:

```bash
pkill -f "gz sim"
```

## Troubleshooting

| Problem | What to do |
|---|---|
| `Package 'anymal_c_gazebo' not found` | Run `source ~/ros2_ws/install/setup.bash` |
| Build cannot find `urdf` or `meshes` | Check the folder layout in Step 2 |
| `Controller already loaded` or a controller fails to start | Stop old simulations with `pkill -f "gz sim"`, then launch again |
| `leg_controller` is not active | Look for the first `[ERROR]` line in the launch terminal |
| You changed a file and nothing happens | Run `colcon build` again from `~/ros2_ws` |

## Package contents

| File | Purpose |
|---|---|
| `launch/gazebo.launch.py` | Starts Gazebo, spawns the robot and starts the controllers |
| `scripts/make_urdf.py` | Adds `ros2_control` and foot friction, fixes mesh paths and renames clashing links |
| `config/controllers.yaml` | Controller settings and PID gains |

## What has been tested

The robot stood and crouched in a headless run using RoboStack's ROS 2 Lyrical packages and a plain CMake build. The `apt` installation, `colcon build` and the Gazebo window have not been tested.

## Limitations

The robot can stand and change pose, but it cannot walk. Walking needs a separate locomotion controller. The model is also a simplified one and has no simulated sensors in this setup.
