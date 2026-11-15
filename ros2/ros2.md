# ROS 2 Environment Setup

These commands assume ROS 2 Lyrical is already installed. Replace `lyrical` with your
installed ROS 2 distribution if needed.

## Install tools and source ROS 2

```bash
export ROS_DISTRO=lyrical
ros2 pkg create --build-type ament_python dd_robot
sudo apt update
sudo apt install python3-rosdep python3-colcon-common-extensions \
  "ros-${ROS_DISTRO}-ros-gz" "ros-${ROS_DISTRO}-rviz2"
```

If rosdep has not been initialized on this machine, run `sudo rosdep init` once.
Then update its package index:

```bash
rosdep update
```

## Install project dependencies and build

From the repository's `ros2` directory:

```bash
cd /path/to/robotics/ros2
rosdep install --from-paths diff_drive_bot --ignore-src -r -y
colcon build --base-paths diff_drive_bot --symlink-install
source install/setup.bash
```

## Launch the differential-drive simulation

```bash
ros2 launch diff_drive_bot simulation.launch.py
```

In another sourced terminal, start RViz:

```bash
ros2 run rviz2 rviz2
```
