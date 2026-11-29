"""End-to-end check against a running swarm:
force one working robot's battery low, then require that (a) it gives its task
back and (b) a DIFFERENT robot completes that same task."""
import sys
import time

import rclpy
from rclpy.node import Node

from swarm_interfaces.msg import (
    BatteryOverride, RobotState, TaskCompleted, TaskReleased)

TIMEOUT = 90.0
MIN_ROBOTS = int(sys.argv[1]) if len(sys.argv) > 1 else 15   # e.g. 6 for the Gazebo world


class Smoke(Node):
    def __init__(self):
        super().__init__('smoke_test')
        self.robots = {}
        self.victim = None
        self.task = None
        self.released_by = None
        self.completed_by = None
        self.create_subscription(RobotState, '/robot_states', self._state, 50)
        self.create_subscription(TaskReleased, '/task_released', self._released, 10)
        self.create_subscription(TaskCompleted, '/task_completed', self._done, 10)
        self.pub = self.create_publisher(BatteryOverride, '/set_battery', 10)

    def _state(self, m):
        self.robots[m.id] = m
        if self.victim is None and m.state == 'EXECUTING' and m.current_task_id > 0 \
                and len(self.robots) >= MIN_ROBOTS:
            self.victim, self.task = m.id, m.current_task_id
            self.get_logger().info(f'victim: robot {m.id} on task {m.current_task_id}')
            self.pub.publish(BatteryOverride(robot_id=m.id, battery=8.0))

    def _released(self, m):
        if m.task_id == self.task and m.robot_id == self.victim and self.released_by is None:
            self.released_by = m.robot_id
            self.get_logger().info(f'robot {m.robot_id} gave back task {m.task_id}: {m.reason}')

    def _done(self, m):
        if m.task_id != self.task:
            return
        if self.released_by is not None:
            self.completed_by = m.robot_id
        elif m.robot_id == self.victim:
            # finished before it could react -- not a handoff; pick a new victim
            self.get_logger().info(f'robot {m.robot_id} finished task {m.task_id} first; retrying')
            self.victim = self.task = None


def main():
    rclpy.init()
    n = Smoke()
    end = time.time() + TIMEOUT
    while rclpy.ok() and time.time() < end and n.completed_by is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    ok = n.completed_by is not None and n.completed_by != n.victim
    print(f'robots seen={len(n.robots)} victim={n.victim} task={n.task} '
          f'released_by={n.released_by} completed_by={n.completed_by}')
    print('PASS' if ok else 'FAIL')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
