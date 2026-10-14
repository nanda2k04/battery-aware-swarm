"""Tiny localhost dashboard: a ROS node that serves one HTML page plus a JSON API.

GET  /              the page
GET  /api/state     swarm snapshot + recent events
POST /api/task      {x, y, priority, work_cost}
POST /api/battery   {robot_id, battery}   (force a robot's battery, for demos/tests)
POST /api/autogen   {enabled}
POST /api/speed     {speed}           (simulation time multiplier)
"""
import json
import os
import threading
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64
from std_srvs.srv import SetBool

from swarm_interfaces.msg import BatteryOverride, SwarmEvent, SwarmState
from swarm_interfaces.srv import AddTask


def _html() -> bytes:
    here = os.path.join(os.path.dirname(__file__), 'web', 'index.html')
    if not os.path.exists(here):
        from ament_index_python.packages import get_package_share_directory
        here = os.path.join(get_package_share_directory('battery_swarm'), 'web', 'index.html')
    with open(here, 'rb') as f:
        return f.read()


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        self.declare_parameter('port', 8080)
        self.declare_parameter('sim_speed', 3.0)
        self.state = None
        self.events = deque(maxlen=60)
        self.lock = threading.Lock()

        self.create_subscription(SwarmState, '/swarm_state', self._on_state, 5)
        self.create_subscription(SwarmEvent, '/swarm_events', self._on_event, 50)
        self.battery_pub = self.create_publisher(BatteryOverride, '/set_battery', 10)
        self.add_task_cli = self.create_client(AddTask, 'add_task')
        self.autogen_cli = self.create_client(SetBool, 'set_auto_gen')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.speed_pub = self.create_publisher(Float64, '/sim_speed', latched)
        self.set_speed(float(self.get_parameter('sim_speed').value))

    def _on_state(self, m: SwarmState):
        snap = {
            'robots': [dict(id=r.id, x=r.x, y=r.y, battery=round(r.battery, 1), state=r.state,
                            workload=r.workload, task=r.current_task_id) for r in m.robots],
            'tasks': [dict(id=t.id, x=t.x, y=t.y, priority=t.priority, status=t.status,
                           work_cost=round(t.work_cost, 1), est=round(t.est_energy, 1),
                           robot=t.assigned_to) for t in m.tasks],
            'bases': [dict(id=b.id, x=b.x, y=b.y) for b in m.bases],
            'stats': dict(fleet=m.fleet_size, active=m.active_tasks, completed=m.completed_count,
                          handoffs=m.handoff_count, avg_battery=round(m.avg_battery, 1),
                          auto_gen=m.auto_gen, speed=round(m.sim_speed, 1)),
        }
        with self.lock:
            self.state = snap

    def _on_event(self, m: SwarmEvent):
        if m.kind == 'completed':
            return  # too chatty for the log; counted in stats
        t = m.stamp.sec % 100000
        with self.lock:
            self.events.appendleft({'t': t, 'kind': m.kind, 'text': m.text})

    def snapshot(self):
        with self.lock:
            return {**(self.state or {'robots': [], 'tasks': [], 'bases': [], 'stats': {}}),
                    'events': list(self.events)}

    def _call(self, client, req, timeout=2.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        done = threading.Event()
        box = {}

        def cb(fut):
            box['r'] = fut.result()
            done.set()
        client.call_async(req).add_done_callback(cb)
        return box.get('r') if done.wait(timeout) else None

    def add_task(self, x, y, priority, work_cost):
        req = AddTask.Request(x=float(x), y=float(y), priority=int(priority), work_cost=float(work_cost))
        res = self._call(self.add_task_cli, req)
        return {'ok': bool(res and res.success), 'task_id': res.task_id if res else -1}

    def set_autogen(self, enabled):
        res = self._call(self.autogen_cli, SetBool.Request(data=bool(enabled)))
        return {'ok': bool(res and res.success)}

    def set_speed(self, speed):
        self.speed_pub.publish(Float64(data=max(0.1, min(20.0, float(speed)))))
        return {'ok': True}

    def set_battery(self, robot_id, battery):
        self.battery_pub.publish(BatteryOverride(robot_id=int(robot_id), battery=float(battery)))
        return {'ok': True}


def make_handler(node: DashboardNode):
    page = _html()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def _send(self, code, body, ctype='application/json'):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/api/state':
                self._send(200, json.dumps(node.snapshot()).encode())
            elif self.path in ('/', '/index.html'):
                self._send(200, page, 'text/html; charset=utf-8')
            else:
                self._send(404, b'{}')

        def do_POST(self):
            try:
                n = int(self.headers.get('Content-Length', 0))
                body = json.loads(self.rfile.read(n) or b'{}')
                if self.path == '/api/task':
                    out = node.add_task(body['x'], body['y'], body.get('priority', 1),
                                        body.get('work_cost', 0))
                elif self.path == '/api/battery':
                    out = node.set_battery(body['robot_id'], body['battery'])
                elif self.path == '/api/speed':
                    out = node.set_speed(body['speed'])
                elif self.path == '/api/autogen':
                    out = node.set_autogen(body['enabled'])
                else:
                    return self._send(404, b'{}')
                self._send(200, json.dumps(out).encode())
            except (KeyError, ValueError) as e:
                self._send(400, json.dumps({'error': str(e)}).encode())

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    port = int(node.get_parameter('port').value)
    server = ThreadingHTTPServer(('0.0.0.0', port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'dashboard on http://localhost:{port}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()
