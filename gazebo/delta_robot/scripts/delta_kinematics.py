#!/usr/bin/env python3
"""IK node. Publish geometry_msgs/Point on /delta/target (metres, base frame, z < 0)."""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float64MultiArray

# Keep in sync with urdf/delta.urdf.xacro
R, r, L, l = 0.20, 0.05, 0.20, 0.45
PHIS = (0.0, 2 * math.pi / 3, 4 * math.pi / 3)


def inverse_kinematics(x, y, z):
    """Return the 12 joint values in controller order, or None if unreachable."""
    shoulders, passive = [], []
    for phi in PHIS:
        px = x * math.cos(phi) + y * math.sin(phi)
        py = -x * math.sin(phi) + y * math.cos(phi)
        a = px + r - R
        A, B = 2 * a * L, -2 * z * L
        C = a * a + py * py + z * z + L * L - l * l
        n = math.hypot(A, B)
        if n < 1e-9 or abs(C) > n:
            return None
        theta = math.atan2(B, A) - math.acos(C / n)
        if not -0.8 <= theta <= 1.6:   # motor travel
            return None
        dx = (a - L * math.cos(theta)) / l
        dy = py / l
        dz = (z + L * math.sin(theta)) / l
        shoulders.append(theta)
        passive += [math.atan2(-dz, dx) - theta, math.asin(max(-1.0, min(1.0, dy)))]
    return shoulders + passive + [x, y, z]


class DeltaNode(Node):
    DT = 0.01
    SPEED = 0.15  # m/s

    def __init__(self):
        super().__init__('delta_kinematics')
        self.demo = self.declare_parameter('demo', True).value
        self.pos = [0.0, 0.0, -0.45]
        self.goal = list(self.pos)
        self.t = 0.0
        self.pub = self.create_publisher(Float64MultiArray, '/delta_controller/commands', 10)
        self.create_subscription(Point, '/delta/target', self.on_target, 10)
        self.create_timer(self.DT, self.step)

    def on_target(self, msg):
        goal = [msg.x, msg.y, msg.z]
        if inverse_kinematics(*goal) is None:
            self.get_logger().warning(f'Unreachable target: {goal}')
            return
        self.demo = False
        self.goal = goal

    def step(self):
        if self.demo:
            self.t += self.DT
            self.goal = [0.08 * math.cos(self.t), 0.08 * math.sin(self.t), -0.45]
        delta = [g - p for g, p in zip(self.goal, self.pos)]
        dist = math.sqrt(sum(d * d for d in delta))
        k = min(1.0, self.SPEED * self.DT / dist) if dist > 0 else 0.0
        nxt = [p + k * d for p, d in zip(self.pos, delta)]
        q = inverse_kinematics(*nxt)
        if q is None:
            self.get_logger().warning('Path leaves workspace, stopping', once=True)
            self.goal = list(self.pos)
            return
        self.pos = nxt
        self.pub.publish(Float64MultiArray(data=q))


def main():
    rclpy.init()
    try:
        rclpy.spin(DeltaNode())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
