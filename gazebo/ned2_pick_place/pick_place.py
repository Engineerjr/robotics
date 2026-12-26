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
