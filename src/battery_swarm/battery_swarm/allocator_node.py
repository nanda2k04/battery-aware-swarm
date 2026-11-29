import os
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64

from swarm_interfaces.msg import (
    Base, RobotState, SwarmEvent, SwarmState, Task, TaskAssignment,
    TaskCompleted, TaskReleased)
from swarm_interfaces.srv import AddTask
from std_srvs.srv import SetBool

from .core.allocator import Allocator, COMPLETED
from .core.robot_model import RobotView
from .core.layout import SHELF_CLEAR, WAREHOUSE_SHELVES, push_out
from .core.tasks import kind_of, random_task
from .ros_params import load_config

TICK = 0.2
STATE_PERIOD = 0.1   # /swarm_state at 10 Hz so the dashboard can animate smoothly


class AllocatorNode(Node):
    def __init__(self):
        super().__init__('allocator_node')
        self.declare_parameter('auto_gen', True)
        self.declare_parameter('auto_gen_rate', 0.5)  # tasks per simulated second (~2/3 of fleet capacity)
        self.declare_parameter('default_work_cost', 4.0)
        cfg, bases = load_config(self)
        self.cfg = cfg
        self.bases = bases
        self.declare_parameter('layout', 'open')        # 'warehouse': shelves (Gazebo world)
        self.obstacles = WAREHOUSE_SHELVES if self.get_parameter('layout').value == 'warehouse' else ()
        self.alloc = Allocator(cfg, bases, self.obstacles)
        # Optional state file: tasks and learned drains survive an allocator restart.
        self.declare_parameter('state_file', '')
        self.state_file = self.get_parameter('state_file').value
        if self.state_file and os.path.exists(self.state_file):
            self.alloc.load(self.state_file)
            self.get_logger().info(f'restored {len(self.alloc.tasks)} tasks from {self.state_file}')
        if self.state_file:
            self.create_timer(5.0, self._save_state)
        self.auto_gen = bool(self.get_parameter('auto_gen').value)
        self.auto_rate = float(self.get_parameter('auto_gen_rate').value)
        self.default_work = float(self.get_parameter('default_work_cost').value)
        self.completed = 0
        self.time_scale = 1.0
        self.rng = random.Random()
        self.true_drain = {}   # display only: the allocator never uses it

        self.assign_pub = self.create_publisher(TaskAssignment, '/task_assignment', 10)
        self.state_pub = self.create_publisher(SwarmState, '/swarm_state', 10)
        self.event_pub = self.create_publisher(SwarmEvent, '/swarm_events', 50)

        self.create_subscription(RobotState, '/robot_states', self._on_robot, 50)
        self.create_subscription(TaskCompleted, '/task_completed', self._on_done, 10)
        self.create_subscription(TaskReleased, '/task_released', self._on_released, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, '/sim_speed', self._on_speed, latched)
        self.create_service(AddTask, 'add_task', self._srv_add_task)
        self.create_service(SetBool, 'set_auto_gen', self._srv_auto_gen)

        self.create_timer(TICK, self._tick)
        self.create_timer(STATE_PERIOD, self._publish_state)
        self.get_logger().info(f'allocator online, {len(bases)} bases, auto_gen={self.auto_gen}')

    # -- events -----------------------------------------------------------

    def _event(self, kind, robot_id=-1, task_id=-1, text=''):
        self.event_pub.publish(SwarmEvent(
            stamp=self.get_clock().now().to_msg(), kind=kind,
            robot_id=int(robot_id), task_id=int(task_id), text=text))

    # -- subscriptions ----------------------------------------------------

    def _on_robot(self, m: RobotState):
        self.true_drain[m.id] = m.true_drain
        self.alloc.update_robot(RobotView(
            m.id, m.x, m.y, m.battery, m.state, m.workload, m.current_task_id,
            m.carrying, m.eta, m.progress, m.task_kind, m.queued_task_id), now=self._now())

    def _on_done(self, m: TaskCompleted):
        self.alloc.on_completed(m.robot_id, m.task_id)
        self.completed += 1
        self._event('completed', m.robot_id, m.task_id, f'Robot {m.robot_id} finished task {m.task_id}')

    def _on_released(self, m: TaskReleased):
        at = (m.x, m.y) if m.set_down else None
        t = self.alloc.on_released(m.robot_id, m.task_id, m.battery, at)
        label = kind_of(t.kind).label if t else 'Task'
        where = f', load set down at ({m.x:.0f}, {m.y:.0f})' if at else ''
        self._event('handoff', m.robot_id, m.task_id,
                    f'R{m.robot_id} gave back {label} T{m.task_id} '
                    f'({m.reason.replace("_", " ")}, {m.battery:.0f}%{where}) -> re-auction')

    def _now(self) -> float:
        """Liveness clock: Gazebo's sim time when use_sim_time (pausing the simulation doesn't make
        every robot look dead), else a monotonic clock (a laptop sleep or NTP jump doesn't either)."""
        if self.get_parameter('use_sim_time').value:
            return self.get_clock().now().nanoseconds * 1e-9
        return time.monotonic()

    def _on_speed(self, m: Float64):
        self.time_scale = max(0.1, min(20.0, m.data))

    # -- services ---------------------------------------------------------

    def _srv_add_task(self, req, res):
        k = kind_of(req.kind)
        work = req.work_cost if req.work_cost > 0 else sum(k.work_energy) / 2
        drop = (req.dx, req.dy) if req.has_drop else None
        x, y = push_out(req.x, req.y, self.obstacles, SHELF_CLEAR)     # never inside a shelf
        drop = push_out(*drop, self.obstacles, SHELF_CLEAR) if drop else None
        try:
            t = self.alloc.add_task(x, y, max(1, req.priority), work, k.name, drop)
        except ValueError as e:
            res.task_id, res.success, res.message = -1, False, str(e)
            return res
        res.task_id, res.success, res.message = t.id, True, 'queued'
        return res

    def _srv_auto_gen(self, req, res):
        self.auto_gen = req.data
        res.success, res.message = True, f'auto_gen={self.auto_gen}'
        return res

    # -- loop -------------------------------------------------------------

    def _tick(self):
        if self.auto_gen and random.random() < self.auto_rate * TICK * self.time_scale:
            self.alloc.add_task(**random_task(self.rng, self.cfg.map_width, self.cfg.map_height, self.bases,
                                              self.obstacles))

        lost = self.alloc.check_liveness(self._now())
        assignments, events = self.alloc.plan()
        events = lost + events
        for a in assignments:
            self.assign_pub.publish(TaskAssignment(
                robot_id=a.robot_id, task_id=a.task.id, x=a.task.x, y=a.task.y,
                priority=a.task.priority, work_cost=a.task.work_cost, kind=a.task.kind,
                has_drop=a.task.drop is not None, dx=float(a.task.dx or 0.0),
                dy=float(a.task.dy or 0.0), work_time=float(a.task.work_time)))
        for kind, rid, tid, text in events:
            self._event(kind, rid, tid, text)

    def _save_state(self):
        try:
            self.alloc.save(self.state_file)
        except OSError as e:                 # full disk etc.: keep running, say so
            self.get_logger().warning(f'could not save state to {self.state_file}: {e}')

    def _publish_state(self):
        robots = list(self.alloc.robots.values())
        tasks = [t for t in self.alloc.tasks.values() if t.status != COMPLETED]
        msg = SwarmState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.robots = [RobotState(id=r.id, x=float(r.x), y=float(r.y), battery=float(r.battery),
                                 state=r.state, workload=r.workload,
                                 current_task_id=r.current_task_id, is_active=r.is_active,
                                 carrying=r.carrying, eta=float(r.eta),
                                 progress=float(r.progress), task_kind=r.task_kind,
                                 queued_task_id=r.queued_task_id,
                                 true_drain=float(self.true_drain.get(r.id, 0.0)),
                                 drain_est=float(self.alloc.belief(r.id).mean
                                                 if self.alloc.belief(r.id).n else 0.0),
                                 drain_n=self.alloc.belief(r.id).n)
                      for r in sorted(robots, key=lambda r: r.id)]
        msg.tasks = [Task(id=t.id, x=t.x, y=t.y, priority=t.priority, work_cost=t.work_cost,
                          est_energy=t.est_energy, status=t.status, assigned_to=t.assigned_to,
                          kind=t.kind, has_drop=t.drop is not None, dx=float(t.dx or 0.0),
                          dy=float(t.dy or 0.0), work_time=float(t.work_time),
                          handoffs=t.handoffs, relocated=t.relocated, root=t.root,
                          leg=t.leg, legs=t.legs)
                     for t in tasks]
        msg.bases = [Base(id=i, x=b[0], y=b[1]) for i, b in enumerate(self.bases)]
        msg.fleet_size = len(robots)
        msg.active_tasks = len(tasks)
        msg.completed_count = self.alloc.jobs_completed   # a relayed transport counts once
        msg.relay_count = self.alloc.relay_count
        msg.handoff_count = self.alloc.handoff_count
        msg.avg_battery = (sum(r.battery for r in robots) / len(robots)) if robots else 0.0
        msg.auto_gen = self.auto_gen
        msg.sim_speed = self.time_scale
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AllocatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
