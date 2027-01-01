# ANYmal C Simulation: Steps (ROS 2 Lyrical)

## 1. Install (once)

```bash
sudo apt update
sudo apt install git unzip python3-numpy python3-colcon-common-extensions \
  ros-lyrical-ros-gz ros-lyrical-gz-ros2-control \
  ros-lyrical-ros2-controllers ros-lyrical-ros2controlcli
```

## 2. Set up the workspace (once)

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/ANYbotics/anymal_c_simple_description.git
touch anymal_c_simple_description/COLCON_IGNORE
unzip ~/Downloads/anymal_c_gazebo_lyrical.zip
```

Skip the `git clone` if the folder is already there.

## 3. Build (after any file change)

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build
```

## 4. Launch the simulation (terminal 1)

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch anymal_c_gazebo gazebo.launch.py
```

Leave this running. If the simulation is paused, press ▶ in Gazebo.

## 5. Check it is ready (terminal 2)

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 topic echo /clock --once
ros2 control list_controllers
```

Continue when the clock prints a time and both controllers are `active`.

## 6. Move the robot (terminal 2)

```bash
ros2 run anymal_c_gazebo move.py walk
```

Other motions: `squat`, `sway`, `tilt`, `twist`, `wave`, `turn`, `all`.

Wait for each one to finish. The script prints the motion name when it starts.

## 7. Stop

Press `Ctrl+C` in terminal 1. If Gazebo stays open in the background:

```bash
pkill -f "gz sim"
```

## If the motion does not start

| Check | Meaning |
|---|---|
| `/clock` prints nothing | The simulation is not running or is paused |
| `leg_controller` is missing or not `active` | Look for the first `[ERROR]` line in terminal 1 |
| `Package 'anymal_c_gazebo' not found` | Source `~/ros2_ws/install/setup.bash` |
