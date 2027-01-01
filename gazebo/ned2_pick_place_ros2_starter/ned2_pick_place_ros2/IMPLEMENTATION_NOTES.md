# Implementation status

This starter implements a simplified six-axis manipulator description, a two-finger
gripper, a Gazebo world, the Gazebo Sim control plugin declaration, three ROS 2
controllers, and a Python trajectory-action demo.

It does not yet include the official Ned2 geometry, a MoveIt 2 SRDF/kinematics setup,
camera perception, grasp-pose generation, collision-aware planning, or verified
physical grasping. The first milestone is to get the model spawned and the controllers
active on the user's exact ROS/Gazebo installation. The model's joint origins and
axes are educational and must be validated in RViz/Gazebo before adding IK.
