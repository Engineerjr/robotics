import math
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

rclpy.init()
node = rclpy.create_node("ur3_move")
client = ActionClient(node, FollowJointTrajectory,
                      "/joint_trajectory_controller/follow_joint_trajectory")
if not client.wait_for_server(timeout_sec=10.0):
    raise SystemExit("No controller found. Is Gazebo running?")

goal = FollowJointTrajectory.Goal()
goal.trajectory.joint_names = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

poses = [[0, -90, 0, -90, 0, 0],          # degrees
         [30, -60, 80, -110, -90, 0],
         [-45, -75, 100, -115, -90, 45],
         [0, -90, 0, -90, 0, 0]]

for i, pose in enumerate(poses, start=1):
    goal.trajectory.points.append(JointTrajectoryPoint(
        positions=[math.radians(a) for a in pose],
        velocities=[0.0] * 6,
        time_from_start=Duration(sec=4 * i)))

send = client.send_goal_async(goal)
rclpy.spin_until_future_complete(node, send)
if not send.result().accepted:
    raise SystemExit("Goal rejected")
print("Moving...")
result = send.result().get_result_async()
rclpy.spin_until_future_complete(node, result)
print("Done, error code:", result.result().result.error_code)
rclpy.shutdown()
