import math
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64

from swarm_interfaces.msg import (
    BatteryOverride, RobotState, TaskAssignment, TaskCompleted, TaskReleased)

from .core.robot_model import RobotModel, TaskSpec
from .ros_params import load_config

STEP_PERIOD = 0.1
STATE_PERIOD = 0.05  # 20 Hz so neighbours can avoid us at high sim speed
MAX_EXTRAPOLATION = 3.0  # simulated seconds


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
        self.neighbors = {}  # id -> (x, y, vx, vy, wall time received)
        self.create_subscription(RobotState, '/robot_states', self._on_neighbor, 50)
        self.create_subscription(TaskAssignment, '/task_assignment', self._on_assignment, 10)
        self.create_subscription(BatteryOverride, '/set_battery', self._on_battery, 10)

        self.time_scale = 1.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, '/sim_speed', self._on_speed, latched)

        # Motion backend: 'kinematic' (built-in planner) or 'nav2' (Gazebo + Nav2 drive the
        # robot; we send NavigateToPose goals and take the real pose from odometry).
        self.declare_parameter('backend', 'kinematic')
        self.nav2 = self.get_parameter('backend').value == 'nav2'
        if self.nav2:
            self._setup_nav2()

        self.create_timer(STEP_PERIOD, self._step)
        # nav2: lidar + costmaps avoid other robots, so 10 Hz state is plenty
        self.create_timer(0.1 if self.nav2 else STATE_PERIOD, self._publish_state)
        self.get_logger().info(
            f'robot {self.robot_id} online (drain x{drain:.2f}, {"nav2" if self.nav2 else "kinematic"}) at '
            f'({self.model.x:.0f}, {self.model.y:.0f})')

    # -- Nav2 backend -------------------------------------------------------------

    def _setup_nav2(self):
        from nav_msgs.msg import Odometry
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        from tf2_ros import StaticTransformBroadcaster
        self._NavigateToPose = NavigateToPose
        ns = f'/robot_{self.robot_id}'
        self.model.external_nav = True
        self._pose = None                # (X, Y, yaw, v) in Gazebo metres
        self._sent = None                # map-unit goal currently sent to Nav2
        self._gen = 0                    # goal generation: ignore results of superseded goals
        self._handle = None
        self._retry_at = 0.0
        self._last_t = None              # sim time of the previous step
        self.create_subscription(Odometry, f'{ns}/odom', self._on_odom, 10)
        self.nav = ActionClient(self, NavigateToPose, f'{ns}/navigate_to_pose')
        self._tf_static = StaticTransformBroadcaster(self)
        self._static_tf()

    def _static_tf(self):
        from geometry_msgs.msg import TransformStamped
        from .gazebo_sim import LIDAR_Z
        now = self.get_clock().now().to_msg()
        out = []
        for parent, child, z in (('map', f'robot_{self.robot_id}/odom', 0.0),
                                 (f'robot_{self.robot_id}/base_link', f'robot_{self.robot_id}/lidar_link', LIDAR_Z)):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, parent, child
            t.transform.translation.z = z
            t.transform.rotation.w = 1.0
            out.append(t)
        self._tf_static.sendTransform(out)

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw, m.twist.twist.linear.x)

    def _drive(self):
        """Keep Nav2's goal in line with what the robot model wants (or cancel it)."""
        from geometry_msgs.msg import PoseStamped
        from .gazebo_sim import to_world
        goal = self.model.nav_goal
        if goal is None:
            if self._sent is not None:
                if self._handle is not None:
                    self._handle.cancel_goal_async()
                self._gen += 1           # a goal still being accepted is now stale: cancelled on arrival
            self._sent, self._handle = None, None
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if goal == self._sent or now < self._retry_at or not self.nav.server_is_ready():
            return
        X, Y = to_world(*goal)
        px, py = self._pose[0], self._pose[1]
        yaw = math.atan2(Y - py, X - px)
        msg = self._NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = X, Y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self._gen += 1
        gen, self._sent = self._gen, goal
        self.nav.send_goal_async(msg, feedback_callback=lambda fb: self._on_feedback(fb, gen, goal)) \
            .add_done_callback(lambda f: self._on_goal_response(f, gen, goal))

    def _on_feedback(self, fb, gen, goal):
        """Nav2's remaining path length (around shelves) feeds the robot's abort check."""
        from .gazebo_sim import S
        if gen == self._gen:
            self.model.nav_feedback(goal, fb.feedback.distance_remaining / S)

    def _on_goal_response(self, fut, gen, goal):
        handle = fut.result()
        if gen != self._gen:
            if handle.accepted:          # superseded or cancelled while Nav2 was accepting it
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._sent, self._retry_at = None, self.get_clock().now().nanoseconds * 1e-9 + 2.0
            return
        self._handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, gen, goal))

    def _on_result(self, fut, gen, goal):
        from action_msgs.msg import GoalStatus
        if gen != self._gen:
            return                       # superseded by a newer goal
        status = fut.result().status
        self._handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.model.nav_succeeded(goal)
        elif status == GoalStatus.STATUS_ABORTED:   # blocked or no path: try another bay / give up
            self.get_logger().info(f'nav goal {goal[0]:.0f},{goal[1]:.0f} aborted')
            self._sent, self._retry_at = None, self.get_clock().now().nanoseconds * 1e-9 + 2.0
            self._emit(self.model.nav_failed(goal))

    def _on_neighbor(self, m: RobotState):
        if m.id != self.robot_id:
            self.neighbors[m.id] = (m.x, m.y, m.vx, m.vy, time.monotonic())

    def _neighbor_positions(self, extra_sim: float):
        """Other robots' positions now, dead-reckoned from their last broadcast."""
        now = time.monotonic()
        out = []
        for x, y, vx, vy, t in self.neighbors.values():
            age = min(MAX_EXTRAPOLATION, (now - t) * self.time_scale + extra_sim)
            out.append((x + vx * age, y + vy * age))
        return out

    def _on_assignment(self, msg: TaskAssignment):
        if msg.robot_id != self.robot_id:
            return
        spec = TaskSpec(msg.task_id, msg.x, msg.y, msg.work_cost, msg.priority,
                        msg.kind or 'pick',
                        msg.dx if msg.has_drop else None, msg.dy if msg.has_drop else None,
                        msg.work_time if msg.work_time > 0 else None)
        self._emit(self.model.assign(spec))

    def _on_battery(self, msg: BatteryOverride):
        if msg.robot_id == self.robot_id:
            self.model.set_battery(msg.battery)
            self.get_logger().info(f'battery forced to {msg.battery:.0f}%')

    def _on_speed(self, msg: Float64):
        if not self.nav2:                # Gazebo sets the pace (sim time)
            self.time_scale = max(0.1, min(20.0, msg.data))

    def _step(self):
        if self.nav2:
            if self._pose is None:       # no odometry yet: Gazebo still starting
                return
            from .gazebo_sim import S, to_map
            X, Y, yaw, v = self._pose
            x, y = to_map(X, Y)
            self.model.sync_pose(x, y, v * math.cos(yaw) / S, -v * math.sin(yaw) / S)
            now = self.get_clock().now().nanoseconds * 1e-9      # sim time: missed ticks still count
            dt = STEP_PERIOD if self._last_t is None else min(0.5, max(0.0, now - self._last_t))
            self._last_t = now
            self._emit(self.model.step(dt, self._neighbor_positions(0.0)))
            self._drive()
            return
        # Simulated time advances time_scale x faster than wall time, in <=0.1s slices.
        sim_dt = STEP_PERIOD * self.time_scale
        slices = max(1, math.ceil(sim_dt / 0.1))
        sub = sim_dt / slices
        for k in range(slices):
            self._emit(self.model.step(sub, self._neighbor_positions(k * sub)))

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
