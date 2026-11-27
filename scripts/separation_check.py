"""Measure the closest approach between any two robots on the live ROS system.

Every robot's last broadcast is dead-reckoned to the same instant (using its
velocity and the current /sim_speed) before distances are compared, so the
result is not skewed by robots broadcasting at different moments.
Prints the minimum centre-to-centre gap; two robots overlap below 26 units.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64

from swarm_interfaces.msg import RobotState

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
MIN_SEP = 26.0


class Check(Node):
    def __init__(self):
        super().__init__('separation_check')
        self.robots = {}
        self.scale = 1.0
        self.create_subscription(RobotState, '/robot_states', self._on_state, 100)
        self.create_subscription(Float64, '/sim_speed', self._on_speed,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.min_gap = float('inf')
        self.worst = None
        self.below = 0
        self.samples = 0
        self.create_timer(0.1, self._sample)

    def _on_speed(self, m):
        self.scale = m.data

    def _on_state(self, m):
        self.robots[m.id] = (m.x, m.y, m.vx, m.vy, time.monotonic())

    def _sample(self):
        now = time.monotonic()
        pts = {i: (x + vx * (now - t) * self.scale, y + vy * (now - t) * self.scale)
               for i, (x, y, vx, vy, t) in self.robots.items()}
        ids = list(pts)
        self.samples += 1
        for a in range(len(ids)):
            for b in range(a + 1, len(ids)):
                g = math.dist(pts[ids[a]], pts[ids[b]])
                if g < MIN_SEP - 0.5:
                    self.below += 1
                if g < self.min_gap:
                    self.min_gap, self.worst = g, (ids[a], ids[b])


def main():
    rclpy.init()
    n = Check()
    end = time.time() + DURATION
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f'speed={n.scale:g}x robots={len(n.robots)} samples={n.samples} '
          f'min_gap={n.min_gap:.1f} (overlap below {MIN_SEP:g}) worst_pair={n.worst} '
          f'pair-samples_below={n.below}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
