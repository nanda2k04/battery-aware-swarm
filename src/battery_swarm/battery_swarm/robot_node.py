import math
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64, Int32

from swarm_interfaces.msg import (
    BatteryOverride, RobotState, TaskAssignment, TaskCompleted, TaskReleased)

from .core.broadcast import Broadcaster
from .core.config import clamp_speed
from .core.robot_model import DEAD, RobotModel, TaskSpec
from .ros_params import load_config

STEP_PERIOD = 0.1
STATE_PERIOD = 0.05  # how often we check whether a broadcast is due (core/broadcast.py)
MAX_EXTRAPOLATION = 3.0  # simulated seconds
NEIGHBOR_TIMEOUT = 5.0   # wall seconds without a broadcast: that robot has crashed where it was


class RobotNode(Node):
    """One robot: moves, spends battery, and validates every assignment with its
    own cost estimate. It gives a task back if it can't afford it."""

    def __init__(self):
        super().__init__('robot_node')
        self.declare_parameter('robot_id', 1)
        self.declare_parameter('start_x', 100.0)
        self.declare_parameter('start_y', 300.0)
        cfg = load_config(self)

        self.robot_id = int(self.get_parameter('robot_id').value)
        # Reproducible per-robot "real" drain, unknown to the allocator.
        drain = 1.0 + random.Random(self.robot_id).uniform(0.0, cfg.drain_variance)
        self.model = RobotModel(
            self.robot_id,
            float(self.get_parameter('start_x').value),
            float(self.get_parameter('start_y').value),
            cfg, drain_factor=drain)

        self.state_pub = self.create_publisher(RobotState, '/robot_states', 10)
        self.done_pub = self.create_publisher(TaskCompleted, '/task_completed', 10)
        self.released_pub = self.create_publisher(TaskReleased, '/task_released', 10)
        self.broadcast = Broadcaster()
        self.neighbors = {}  # id -> (x, y, vx, vy, wall time received, state)
        self.create_subscription(RobotState, '/robot_states', self._on_neighbor, 50)
        self.create_subscription(TaskAssignment, '/task_assignment', self._on_assignment, 10)
        self.create_subscription(BatteryOverride, '/set_battery', self._on_battery, 10)
        self.create_subscription(Int32, '/robot_pickup', self._on_pickup, 10)

        self.time_scale = 1.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, '/sim_speed', self._on_speed, latched)

        # Motion backend: 'kinematic' (built-in simulation) or 'nav2' (a real robot, or Gazebo
        # standing in for one: Nav2 drives, AMCL localizes, the BMS reports the battery).
        self.declare_parameter('backend', 'kinematic')
        self.backend = None
        if self.get_parameter('backend').value == 'nav2':
            from .nav2_backend import Nav2Backend
            self.backend = Nav2Backend(self, self.model, self.robot_id)
            self._last_t = None
        self.create_timer(STEP_PERIOD, self._step)
        self.create_timer(STATE_PERIOD, self._publish_state)
        self.get_logger().info(
            f'robot {self.robot_id} online (drain x{drain:.2f}) at '
            f'({self.model.x:.0f}, {self.model.y:.0f})')

    def _on_neighbor(self, m: RobotState):
        if m.id != self.robot_id:
            self.neighbors[m.id] = (m.x, m.y, m.vx, m.vy, time.monotonic(), m.state)

    def _neighbor_positions(self, extra_sim: float):
        """Other robots' positions now, dead-reckoned from their last broadcast, and those
        of the ones that are dead or have crashed (they stay where they were last seen)."""
        now = time.monotonic()
        out, dead = [], []
        for x, y, vx, vy, t, state in self.neighbors.values():
            if state == DEAD or now - t > NEIGHBOR_TIMEOUT:
                dead.append((x, y))
                vx = vy = 0.0
            age = min(MAX_EXTRAPOLATION, (now - t) * self.time_scale + extra_sim)
            out.append((x + vx * age, y + vy * age))
        return out, dead

    def _on_assignment(self, msg: TaskAssignment):
        if msg.robot_id != self.robot_id:
            return
        spec = TaskSpec(msg.task_id, msg.x, msg.y, msg.work_cost, msg.priority,
                        msg.kind or 'pick',
                        msg.dx if msg.has_drop else None, msg.dy if msg.has_drop else None,
                        msg.work_time if msg.work_time > 0 else None)
        self._emit(self.model.assign(spec))

    def _on_battery(self, msg: BatteryOverride):
        if msg.robot_id == self.robot_id and self.backend is None:   # nav2: the BMS takes overrides
            self.model.set_battery(msg.battery)
            self.get_logger().info(f'battery forced to {msg.battery:.0f}%')

    def _on_pickup(self, msg: Int32):
        self.neighbors.pop(msg.data, None)       # gone from where it lay; it broadcasts again if it can
        if msg.data == self.robot_id and self.model.recover(self._neighbor_positions(0.0)[0]):
            self.get_logger().info('picked up by a worker, now charging')

    def _on_speed(self, msg: Float64):
        self.time_scale = clamp_speed(msg.data)

    def _step(self):
        if self.backend is not None:
            if not self.backend.localize():      # no pose or battery reading yet
                return
            now = self.get_clock().now().nanoseconds * 1e-9      # sim time in Gazebo
            dt = STEP_PERIOD if self._last_t is None else min(0.5, max(0.0, now - self._last_t))
            self._last_t = now
            self._emit(self.model.step(dt, *self._neighbor_positions(0.0)))
            self.backend.drive()
            return
        # Simulated time advances time_scale x faster than wall time, in <=0.1s slices.
        sim_dt = STEP_PERIOD * self.time_scale
        slices = max(1, math.ceil(sim_dt / 0.1))
        sub = sim_dt / slices
        for k in range(slices):
            self._emit(self.model.step(sub, *self._neighbor_positions(k * sub)))

    def _emit(self, events):
        for kind, task_id, reason, at in events:
            if kind == 'completed':
                self.done_pub.publish(TaskCompleted(robot_id=self.robot_id, task_id=task_id))
            else:
                self.get_logger().info(f'gave back task {task_id}: {reason}')
                self.released_pub.publish(TaskReleased(
                    robot_id=self.robot_id, task_id=task_id,
                    reason=reason, battery=float(self.model.battery),
                    set_down=at is not None,
                    x=float(at[0]) if at else 0.0, y=float(at[1]) if at else 0.0))

    def _publish_state(self):
        v = self.model.view()
        moving = bool(self.model.vx or self.model.vy)
        if not self.broadcast.due(time.monotonic(), v, moving):
            return
        self.state_pub.publish(RobotState(
            id=v.id, x=float(v.x), y=float(v.y), battery=float(v.battery), state=v.state,
            workload=v.workload, current_task_id=v.current_task_id, is_active=v.is_active,
            vx=float(self.model.vx), vy=float(self.model.vy), carrying=v.carrying,
            eta=float(v.eta), progress=float(v.progress), task_kind=v.task_kind,
            queued_task_id=v.queued_task_id, true_drain=float(self.model.drain_factor)))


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
