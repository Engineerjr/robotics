  ```bash
    >ros preview 

To run Niryo Robot in RViz
source /opt/ros/lyrical/setup.bash
mkdir -p ~/ned2_ws/src
cd ~/ned2_ws/src
git clone https://github.com/NiryoRobotics/ned-ros2-driver.git
cd ~/ned2_ws
colcon build --packages-select niryo_ned_description
source install/setup.bash

ros2 launch niryo_ned_description view_robot.launch.py

To run the gazebo file for Niryo Robot
source /opt/ros/lyrical/setup.bash
source ~/ned2_ws/install/setup.bash
ros2 launch ~/ned2_sim/ned2_gazebo.launch.py
   