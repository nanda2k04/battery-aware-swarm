"""Dock detector emulator: one per simulated robot, standing in for the camera + tag (or charger
shape) detector a real AMR uses for the last metre of docking, where map localization (~10 cm)
is not precise enough for the charging contacts (~5 cm).

It publishes robot_N/detected_dock_pose (geometry_msgs/PoseStamped, in the robot's base frame)
for the nearest charger that is within RANGE and in front of the robot (FOV), with small noise,
as Nav2's docking server expects (SimpleChargingDock, use_external_detection_pose). Uses Gazebo
ground truth because it emulates a sensor; the robot software only sees the detection.
"""
import math
import random

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .world import docks

RANGE = 2.0             # m: the detector sees a charger up to this far ...
FOV = math.radians(60)  # ... within this angle either side of straight ahead
NOISE = (0.01, 0.01)    # m, rad (std dev)


class DockDetector(Node):
    def __init__(self):
        super().__init__('dock_detector')
        self.declare_parameter('robot_id', 1)
        self.id = int(self.get_parameter('robot_id').value)
        self.docks = [d['pose'] for d in docks()]
        self.rng = random.Random(7000 + self.id)
        self.pose = None
        ns = f'/robot_{self.id}'
        self.pub = self.create_publisher(PoseStamped, f'{ns}/detected_dock_pose', 10)
        self.create_subscription(Odometry, f'{ns}/ground_truth', self._on_truth, 10)
        self.create_timer(0.1, self._tick)

    def _on_truth(self, m: Odometry):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def _tick(self):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        best = None
        for X, Y, dyaw in self.docks:
            d = math.hypot(X - x, Y - y)
            bearing = math.atan2(Y - y, X - x) - yaw
            bearing = math.atan2(math.sin(bearing), math.cos(bearing))
            if d <= RANGE and (d < 0.3 or abs(bearing) <= FOV) and (best is None or d < best[0]):
                best = (d, X, Y, dyaw)
        if best is None:
            return
        _, X, Y, dyaw = best
        c, s = math.cos(-yaw), math.sin(-yaw)           # world -> robot frame
        rx, ry = c * (X - x) - s * (Y - y), s * (X - x) + c * (Y - y)
        ryaw = dyaw - yaw + self.rng.gauss(0, NOISE[1])
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'robot_{self.id}/base_footprint'
        msg.pose.position.x = rx + self.rng.gauss(0, NOISE[0])
        msg.pose.position.y = ry + self.rng.gauss(0, NOISE[0])
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(ryaw / 2), math.cos(ryaw / 2)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DockDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
