import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64

from swarm_interfaces.msg import (
    BatteryOverride, RobotState, TaskAssignment, TaskCompleted, TaskReleased)

from .core.robot_model import RobotModel, TaskSpec
from .ros_params import load_config

STEP_PERIOD = 0.1
STATE_PERIOD = 0.2


class RobotNode(Node):
    """One robot: moves, spends battery, and validates every assignment with its
    own cost estimate. It gives a task back if it can't afford it."""

    def __init__(self):
        super().__init__('robot_node')
        self.declare_parameter('robot_id', 1)
        self.declare_parameter('start_x', 100.0)
        self.declare_parameter('start_y', 300.0)
        cfg, bases = load_config(self)

        self.robot_id = int(self.get_parameter('robot_id').value)
        # Reproducible per-robot "real" drain, unknown to the allocator.
        drain = 1.0 + random.Random(self.robot_id).uniform(0.0, cfg.drain_variance)
        self.model = RobotModel(
            self.robot_id,
            float(self.get_parameter('start_x').value),
            float(self.get_parameter('start_y').value),
            cfg, bases, drain_factor=drain)

        self.state_pub = self.create_publisher(RobotState, '/robot_states', 10)
        self.done_pub = self.create_publisher(TaskCompleted, '/task_completed', 10)
        self.released_pub = self.create_publisher(TaskReleased, '/task_released', 10)
        self.create_subscription(TaskAssignment, '/task_assignment', self._on_assignment, 10)
        self.create_subscription(BatteryOverride, '/set_battery', self._on_battery, 10)

        self.time_scale = 1.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, '/sim_speed', self._on_speed, latched)

        self.create_timer(STEP_PERIOD, self._step)
        self.create_timer(STATE_PERIOD, self._publish_state)
        self.get_logger().info(
            f'robot {self.robot_id} online (drain x{drain:.2f}) at '
            f'({self.model.x:.0f}, {self.model.y:.0f})')

    def _on_assignment(self, msg: TaskAssignment):
        if msg.robot_id != self.robot_id:
            return
        spec = TaskSpec(msg.task_id, msg.x, msg.y, msg.work_cost, msg.priority)
        self._emit(self.model.assign(spec))

    def _on_battery(self, msg: BatteryOverride):
        if msg.robot_id == self.robot_id:
            self.model.set_battery(msg.battery)
            self.get_logger().info(f'battery forced to {msg.battery:.0f}%')

    def _on_speed(self, msg: Float64):
        self.time_scale = max(0.1, min(20.0, msg.data))

    def _step(self):
        # Simulated time advances time_scale x faster than wall time, in <=0.1s slices.
        sim_dt = STEP_PERIOD * self.time_scale
        slices = max(1, math.ceil(sim_dt / 0.1))
        for _ in range(slices):
            self._emit(self.model.step(sim_dt / slices))

    def _emit(self, events):
        for kind, task_id, reason in events:
            if kind == 'completed':
                self.done_pub.publish(TaskCompleted(robot_id=self.robot_id, task_id=task_id))
            else:
                self.get_logger().info(f'gave back task {task_id}: {reason}')
                self.released_pub.publish(TaskReleased(
                    robot_id=self.robot_id, task_id=task_id,
                    reason=reason, battery=float(self.model.battery)))

    def _publish_state(self):
        v = self.model.view()
        self.state_pub.publish(RobotState(
            id=v.id, x=float(v.x), y=float(v.y), battery=float(v.battery), state=v.state,
            workload=v.workload, current_task_id=v.current_task_id, is_active=v.is_active))


def main(args=None):
    rclpy.init(args=args)
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
