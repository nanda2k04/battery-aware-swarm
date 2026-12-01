"""BMS emulator: one per simulated robot, standing in for the battery management system of a
real AMR. It publishes the standard sensor_msgs/BatteryState that a real BMS driver would, so
the robot software above it is the same in simulation and on hardware.

The energy physics live here and are hidden from the robot software:
  - driving drains in proportion to the distance actually driven (Gazebo ground truth), at the
    fleet's nominal rate x this robot's hidden drain factor x a hidden per-mission factor
    (noise, rare spikes, wear and a fleet-wide factor, as configured), x loaded_drain while
    carrying;
  - work at a shelf drains the task kind's average work energy over its work time;
  - the battery charges only while the charging contacts touch a charger (robot within
    CONTACT of a dock pose), and then reports a positive current: that is how Nav2's docking
    server sees that docking succeeded.
"""
import math
import random

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState

from battery_swarm.core.config import SwarmConfig
from battery_swarm.core.energy import charge_rate
from battery_swarm.core.tasks import KINDS
from battery_swarm.ros_params import load_config
from swarm_interfaces.msg import BatteryOverride, RobotState

from .world import S, docks

CONTACT = 0.06        # m: charging contacts touch the charger when the robot is this close to a dock pose
RATE = 10.0           # Hz
VOLTAGE = (44.0, 54.6)  # 48 V Li-ion pack, empty..full (display only)


class Bms(Node):
    def __init__(self):
        super().__init__('bms')
        self.declare_parameter('robot_id', 1)
        self.cfg: SwarmConfig = load_config(self)
        self.id = int(self.get_parameter('robot_id').value)
        rng = random.Random(self.id)                    # same hidden factor as the kinematic robot
        self.drain = 1.0 + rng.uniform(0.0, self.cfg.drain_variance)
        self.rng = random.Random(1000 + self.id)
        self.mission = 1.0
        self.soc = 100.0
        self.pose = None                                # ground truth (m)
        self.state, self.task, self.kind, self.carrying = 'IDLE', -1, '', False
        self.t0 = None
        self.docks = [(d['pose'][0], d['pose'][1]) for d in docks()]
        ns = f'/robot_{self.id}'
        self.pub = self.create_publisher(BatteryState, f'{ns}/battery_state', 10)
        self.create_subscription(Odometry, f'{ns}/ground_truth', self._on_truth, 10)
        self.create_subscription(RobotState, '/robot_states', self._on_state, 50)
        self.create_subscription(BatteryOverride, '/set_battery', self._on_override, 10)
        self._last = None
        self.create_timer(1.0 / RATE, self._tick)

    def _on_truth(self, m: Odometry):
        p = m.pose.pose.position
        self.pose = (p.x, p.y)

    def _on_state(self, m: RobotState):
        if m.id != self.id:
            return
        if m.current_task_id != self.task and m.current_task_id > 0:
            self._new_mission()
        self.state, self.task, self.kind, self.carrying = m.state, m.current_task_id, m.task_kind, m.carrying

    def _on_override(self, m: BatteryOverride):
        if m.robot_id == self.id:
            self.soc = max(0.0, min(100.0, float(m.battery)))

    def _new_mission(self):
        """A hidden factor for the mission just started (what nobody can know in advance)."""
        c = self.cfg
        self.mission = max(0.5, self.rng.gauss(1.0, c.drain_noise)) if c.drain_noise > 0 else 1.0
        if c.drain_spike_prob > 0 and self.rng.random() < c.drain_spike_prob:
            self.mission *= 1.0 + c.drain_spike_size
        if c.drain_common_amp > 0:
            t = self.get_clock().now().nanoseconds * 1e-9
            self.mission *= 1.0 + c.drain_common_amp * math.sin(2 * math.pi * t / c.drain_common_period)
        if c.drain_aging > 0:
            self.drain *= 1.0 + c.drain_aging

    def _charging(self) -> bool:
        return self.pose is not None and any(math.hypot(self.pose[0] - x, self.pose[1] - y) <= CONTACT
                                             for x, y in self.docks)

    def _tick(self):
        c = self.cfg
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.t0 is None else max(0.0, min(1.0, now - self.t0))
        self.t0 = now
        moved = 0.0
        if self.pose is not None and self._last is not None:
            moved = math.hypot(self.pose[0] - self._last[0], self.pose[1] - self._last[1]) / S   # layout units
        self._last = self.pose
        charging = self._charging()
        before = self.soc
        if charging:
            self.soc = min(c.battery_max, self.soc + charge_rate(c, self.soc) * dt)
        elif self.soc > 0:
            load = c.loaded_drain if self.carrying else 1.0
            used = moved * c.energy_per_unit * self.drain * self.mission * load
            if self.state == 'WORKING' and self.kind in KINDS:
                k = KINDS[self.kind]
                used += sum(k.work_energy) / 2 / max(k.work_time, 0.1) * dt * self.drain * self.mission
            self.soc = max(0.0, self.soc - used)
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'robot_{self.id}/base_link'
        msg.percentage = float(self.soc / 100.0)
        msg.voltage = float(VOLTAGE[0] + (VOLTAGE[1] - VOLTAGE[0]) * self.soc / 100.0)
        msg.current = float(2.0 if charging else -(before - self.soc) / max(dt, 1e-3))   # A, + = charging
        msg.design_capacity = msg.capacity = 40.0
        msg.charge = float(40.0 * self.soc / 100.0)
        msg.present = True
        msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                                   else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Bms()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
