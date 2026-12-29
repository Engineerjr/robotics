# Delta robot (ROS 2 Lyrical + Gazebo Jetty, Ubuntu 26.04)

## Install
    sudo apt install ros-lyrical-ros-gz ros-lyrical-gz-ros2-control \
      ros-lyrical-ros2-control ros-lyrical-ros2-controllers ros-lyrical-xacro

## Build and run
    mkdir -p ~/delta_ws/src && cd ~/delta_ws/src
    unzip /path/to/delta_robot.zip
    cd ~/delta_ws
    source /opt/ros/lyrical/setup.bash
    colcon build --symlink-install
    source install/setup.bash
    ros2 launch delta_robot sim.launch.py

The platform traces a circle. To command a point (stops the demo):

    ros2 topic pub --once /delta/target geometry_msgs/msg/Point "{x: 0.1, y: 0.05, z: -0.5}"

## Model note
This is a kinematic model. The closed loops are not physical constraints:
the node computes all 12 joints so the links stay connected. It suits IK,
trajectory and control-interface work, not force or torque studies.
There are no collision shapes, and each forearm is a single rod.
