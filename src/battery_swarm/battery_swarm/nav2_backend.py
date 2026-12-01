"""Nav2 backend of the robot agent: the same code on a real robot and in Gazebo.

The robot's decision logic (core/robot_model.py, external mode) asks to go somewhere
(`nav_goal` = (point, dock?)); this backend turns that into standard ROS 2 / Nav2 calls and
reports back. It uses only interfaces a real AMR exposes:
  pose     TF map -> robot_N/base_footprint (AMCL + EKF; never ground truth)
  battery  robot_N/battery_state (sensor_msgs/BatteryState from the BMS)
  driving  robot_N/navigate_through_poses, waypoints = the warehouse route (one-way aisles)
  charging robot_N/dock_robot / robot_N/undock_robot (Nav2 docking server, dock id = bay_<k>)
"""
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import DockRobot, NavigateThroughPoses, UndockRobot
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from tf2_ros import Buffer, TransformListener

from .frames import S, docks, to_map, to_world

RETRY_AFTER = 2.0     # s (node clock) before re-sending a goal that failed or was rejected


class Nav2Backend:
    def __init__(self, node, model, robot_id: int):
        self.node, self.model, self.id = node, model, robot_id
        model.external = True
        ns = f'/robot_{robot_id}'
        self.base = f'robot_{robot_id}/base_footprint'
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, node)
        self.battery = None
        node.create_subscription(BatteryState, f'{ns}/battery_state', self._on_battery, 10)
        self.nav = ActionClient(node, NavigateThroughPoses, f'{ns}/navigate_through_poses')
        self.dock = ActionClient(node, DockRobot, f'{ns}/dock_robot')
        self.undock = ActionClient(node, UndockRobot, f'{ns}/undock_robot')
        self.dock_ids = {d['point']: d['id'] for d in docks()}
        self.docked_at = model.bay                        # robots start parked in a charging bay
        self.sent = None                                  # (point, dock?) currently with Nav2
        self.kind = None                                  # 'nav' | 'dock' | 'undock'
        self.handle = None
        self.gen = 0                                      # ignore results of superseded goals
        self.retry_at = 0.0
        self.last_pose = None

    # -- inputs ---------------------------------------------------------------

    def _on_battery(self, m: BatteryState):
        self.battery = 100.0 * m.percentage

    def _now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def localize(self) -> bool:
        """Feed the robot model its localized pose and the BMS reading. False until both exist."""
        try:
            t = self.tf.lookup_transform('map', self.base, Time(), timeout=Duration(seconds=0.0))
        except Exception:
            return False
        if self.battery is None:
            return False
        X, Y = t.transform.translation.x, t.transform.translation.y
        x, y = to_map(X, Y)
        now = self._now()
        vx = vy = 0.0
        if self.last_pose is not None and now > self.last_pose[2]:
            dt = now - self.last_pose[2]
            vx, vy = (x - self.last_pose[0]) / dt, (y - self.last_pose[1]) / dt
        self.last_pose = (x, y, now)
        self.model.sync_pose(x, y, vx, vy)
        self.model.battery = max(0.0, min(self.model.cfg.battery_max, self.battery))
        return True

    # -- outputs --------------------------------------------------------------

    def drive(self):
        """Keep Nav2 doing what the robot model asks for, one request at a time."""
        want = self.model.nav_goal
        if self.model.nav_restart:                        # stalled (gridlock): drop the stuck goal,
            self.model.nav_restart = False                # resend along a route around the jam
            if self.kind in ('nav', 'dock'):
                self._cancel()
                self.retry_at = self._now() + RETRY_AFTER
        if want is None:
            if self.sent is not None and self.kind == 'nav':
                self._cancel()
            return
        point, dock = want
        if self.kind == 'undock' or (self.sent == want and self.kind in ('nav', 'dock')):
            return                                        # in progress
        if self.sent is not None and self.sent != want:
            self._cancel()
        if self._now() < self.retry_at:
            return
        if dock and self.docked_at == point:
            self.model.nav_succeeded(point)               # already on that charger
            return
        if self.docked_at is not None:
            return self._send_undock()                    # leave the charger before driving off
        if dock:
            self._send_dock(point)
        else:
            self._send_nav(point)

    def _cancel(self):
        if self.handle is not None:
            self.handle.cancel_goal_async()
        self.gen += 1
        self.sent, self.kind, self.handle = None, None, None

    def _pose(self, X, Y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.node.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = X, Y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def _send_nav(self, point):
        if not self.nav.server_is_ready():
            return
        here = (self.model.x, self.model.y)
        wps = [w for w in self.model.energy.layout.route(here, point) if math.hypot(w[0] - here[0], w[1] - here[1]) > 4.0]
        if not wps or wps[-1] != point:
            wps.append(point)
        world = [to_world(*w) for w in wps]
        prev = to_world(*here)
        goal = NavigateThroughPoses.Goal()
        for X, Y in world:
            goal.poses.append(self._pose(X, Y, math.atan2(Y - prev[1], X - prev[0])))
            prev = (X, Y)
        self._send(self.nav, goal, (point, False), 'nav', self._on_nav_feedback)

    def _send_dock(self, point):
        if not self.dock.server_is_ready():
            return
        goal = DockRobot.Goal()
        goal.use_dock_id, goal.dock_id, goal.navigate_to_staging_pose = True, self.dock_ids[point], True
        self._send(self.dock, goal, (point, True), 'dock')

    def _send_undock(self):
        if not self.undock.server_is_ready():
            return
        goal = UndockRobot.Goal()
        goal.dock_type, goal.max_undocking_time = 'charging_dock', 30.0
        self._send(self.undock, goal, None, 'undock')

    def _send(self, client, goal, want, kind, feedback=None):
        self.gen += 1
        gen = self.gen
        self.sent, self.kind = want, kind
        fut = client.send_goal_async(goal, feedback_callback=feedback) if feedback else client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._on_accepted(f, gen, want, kind))

    def _on_accepted(self, fut, gen, want, kind):
        handle = fut.result()
        if gen != self.gen:
            if handle.accepted:
                handle.cancel_goal_async()                # superseded while Nav2 was accepting it
            return
        if not handle.accepted:
            self.sent, self.kind, self.retry_at = None, None, self._now() + RETRY_AFTER
            return
        self.handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, gen, want, kind))

    def _on_nav_feedback(self, fb):
        if self.kind == 'nav' and self.sent is not None:
            self.model.nav_feedback(self.sent[0], fb.feedback.distance_remaining / S)

    def _on_result(self, fut, gen, want, kind):
        if gen != self.gen:
            return
        res = fut.result()
        ok = res.status == GoalStatus.STATUS_SUCCEEDED and (kind == 'nav' or getattr(res.result, 'success', True))
        self.sent, self.kind, self.handle = None, None, None
        if kind == 'undock':
            if ok or res.status == GoalStatus.STATUS_ABORTED:
                self.docked_at = None                     # off the charger (or never really on it)
            else:
                self.retry_at = self._now() + RETRY_AFTER
            return
        point = want[0]
        if ok:
            if kind == 'dock':
                self.docked_at = point
            self.model.nav_succeeded(point)
        elif res.status != GoalStatus.STATUS_CANCELED:
            self.node.get_logger().info(f'{kind} to {point[0]:.0f},{point[1]:.0f} failed')
            self.retry_at = self._now() + RETRY_AFTER
            self.node._emit(self.model.nav_failed(point))
