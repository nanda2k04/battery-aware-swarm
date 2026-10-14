import random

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
from .ros_params import load_config

TICK = 0.2


class AllocatorNode(Node):
    def __init__(self):
        super().__init__('allocator_node')
        self.declare_parameter('auto_gen', True)
        self.declare_parameter('auto_gen_rate', 0.8)  # tasks / second
        self.declare_parameter('default_work_cost', 4.0)
        cfg, bases = load_config(self)
        self.cfg = cfg
        self.bases = bases
        self.alloc = Allocator(cfg, bases)
        self.auto_gen = bool(self.get_parameter('auto_gen').value)
        self.auto_rate = float(self.get_parameter('auto_gen_rate').value)
        self.default_work = float(self.get_parameter('default_work_cost').value)
        self.completed = 0
        self.time_scale = 1.0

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
        self.create_timer(TICK, self._publish_state)
        self.get_logger().info(f'allocator online, {len(bases)} bases, auto_gen={self.auto_gen}')

    # -- events -----------------------------------------------------------

    def _event(self, kind, robot_id=-1, task_id=-1, text=''):
        self.event_pub.publish(SwarmEvent(
            stamp=self.get_clock().now().to_msg(), kind=kind,
            robot_id=int(robot_id), task_id=int(task_id), text=text))

    # -- subscriptions ----------------------------------------------------

    def _on_robot(self, m: RobotState):
        self.alloc.update_robot(RobotView(
            m.id, m.x, m.y, m.battery, m.state, m.workload, m.current_task_id))

    def _on_done(self, m: TaskCompleted):
        self.alloc.on_completed(m.robot_id, m.task_id)
        self.completed += 1
        self._event('completed', m.robot_id, m.task_id, f'Robot {m.robot_id} finished task {m.task_id}')

    def _on_released(self, m: TaskReleased):
        self.alloc.on_released(m.robot_id, m.task_id, m.battery)
        self._event('handoff', m.robot_id, m.task_id,
                    f'Robot {m.robot_id} gave back task {m.task_id} '
                    f'({m.reason}, battery {m.battery:.0f}%) -> re-auction')

    def _on_speed(self, m: Float64):
        self.time_scale = max(0.1, min(20.0, m.data))

    # -- services ---------------------------------------------------------

    def _srv_add_task(self, req, res):
        work = req.work_cost if req.work_cost > 0 else self.default_work
        t = self.alloc.add_task(req.x, req.y, max(1, req.priority), work)
        res.task_id, res.success, res.message = t.id, True, 'queued'
        return res

    def _srv_auto_gen(self, req, res):
        self.auto_gen = req.data
        res.success, res.message = True, f'auto_gen={self.auto_gen}'
        return res

    # -- loop -------------------------------------------------------------

    def _tick(self):
        if self.auto_gen and random.random() < self.auto_rate * TICK * self.time_scale:
            self.alloc.add_task(
                random.uniform(30, self.cfg.map_width - 30),
                random.uniform(30, self.cfg.map_height - 30),
                random.randint(1, 5), random.uniform(2.0, 8.0))

        assignments, events = self.alloc.plan()
        for a in assignments:
            self.assign_pub.publish(TaskAssignment(
                robot_id=a.robot_id, task_id=a.task.id, x=a.task.x, y=a.task.y,
                priority=a.task.priority, work_cost=a.task.work_cost))
        for kind, rid, tid, text in events:
            self._event(kind, rid, tid, text)

    def _publish_state(self):
        robots = list(self.alloc.robots.values())
        tasks = [t for t in self.alloc.tasks.values() if t.status != COMPLETED]
        msg = SwarmState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.robots = [RobotState(id=r.id, x=float(r.x), y=float(r.y), battery=float(r.battery),
                                 state=r.state, workload=r.workload,
                                 current_task_id=r.current_task_id, is_active=r.is_active)
                      for r in sorted(robots, key=lambda r: r.id)]
        msg.tasks = [Task(id=t.id, x=t.x, y=t.y, priority=t.priority, work_cost=t.work_cost,
                          est_energy=t.est_energy, status=t.status, assigned_to=t.assigned_to)
                     for t in tasks]
        msg.bases = [Base(id=i, x=b[0], y=b[1]) for i, b in enumerate(self.bases)]
        msg.fleet_size = len(robots)
        msg.active_tasks = len(tasks)
        msg.completed_count = self.completed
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
