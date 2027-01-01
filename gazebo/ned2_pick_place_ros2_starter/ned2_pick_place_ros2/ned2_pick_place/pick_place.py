import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray

class PickPlaceDemo(Node):
    # Demonstration joint targets; they are not calculated by inverse kinematics.
    def __init__(self):
        super().__init__('pick_place_demo')
        self.client = ActionClient(self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory')
        self.gripper_pub = self.create_publisher(Float64MultiArray,
            '/gripper_controller/commands', 10)
        self.joints = ['joint_1','joint_2','joint_3','joint_4','joint_5','joint_6']

    def gripper(self, value):
        msg = Float64MultiArray()
        msg.data = [float(value), float(value)]
        self.gripper_pub.publish(msg)
        self.get_logger().info(f'Gripper command: {value:.3f} m')

    def move(self, positions, duration=3.0):
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Trajectory action server not available')
            return False
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = self.joints
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in positions]
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration % 1.0) * 1e9)
        traj.points = [point]
        goal.trajectory = traj
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('Trajectory goal rejected')
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        return result is not None and result.result.error_code == 0

def main():
    rclpy.init()
    node = PickPlaceDemo()
    home       = [0.0, -0.35, 0.75, 0.0, -0.40, 0.0]
    approach   = [0.0,  0.20, 0.90, 0.0, -1.00, 0.0]
    grasp      = [0.0,  0.35, 1.00, 0.0, -1.25, 0.0]
    lift       = [0.0,  0.10, 0.85, 0.0, -0.95, 0.0]
    place      = [-0.55, 0.15, 0.85, 0.0, -1.00, 0.0]
    place_down = [-0.55, 0.30, 0.95, 0.0, -1.20, 0.0]
    try:
        node.gripper(0.035)
        for label, pose in [('home', home), ('approach', approach), ('grasp', grasp)]:
            node.get_logger().info(f'Moving to {label}')
            if not node.move(pose):
                return
        node.gripper(0.010)
        node.move(lift)
        node.move(place)
        node.move(place_down)
        node.gripper(0.035)
        node.move(home)
        node.get_logger().info('Demo sequence finished')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
