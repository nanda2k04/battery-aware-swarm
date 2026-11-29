"""Tiny localhost dashboard: a ROS node that serves one HTML page plus a JSON API.

GET  /              the page
GET  /api/state     swarm snapshot + recent events + task-kind catalogue + short history
POST /api/task      {x, y, priority, work_cost?, kind?, dx?, dy?}   (transport needs dx, dy)
POST /api/battery   {robot_id, battery}   (force a robot's battery, for demos/tests)
POST /api/autogen   {enabled}
POST /api/speed     {speed}           (simulation time multiplier)
"""
import hashlib
import json
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64
from std_srvs.srv import SetBool

from battery_swarm.core.config import SwarmConfig, clamp_speed
from battery_swarm.core.layout import OpenFloor, Warehouse
from battery_swarm.core.tasks import KINDS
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
        self._plan_key, self._plan, self._lay = None, {}, None
        self.events = deque(maxlen=60)
        self.history = deque(maxlen=120)       # one sample per wall-clock second
        self._last_sample = 0.0
        self.lock = threading.Lock()
        self.build = hashlib.sha1(_html()).hexdigest()[:12]   # page version: open pages reload when it changes
        self.kinds = [dict(name=k.name, label=k.label, work_time=k.work_time,
                           two_point=k.two_point, energy=list(k.work_energy))
                      for k in KINDS.values()]
        c = SwarmConfig()   # the shared defaults the robot and allocator nodes run with
        self.limits = dict(low=c.low_battery_return, reserve=c.reserve, floor=c.safety_floor,
                           resume=c.resume_charge, prior=1.0 + c.drain_variance / 2.0)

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
            'ts': m.stamp.sec + m.stamp.nanosec * 1e-9,   # allocator time of this snapshot
            'robots': [dict(id=r.id, x=round(r.x, 1), y=round(r.y, 1), battery=round(r.battery, 1),
                            state=r.state, workload=r.workload, task=r.current_task_id,
                            carrying=r.carrying, eta=round(r.eta, 1),
                            progress=round(r.progress, 3), kind=r.task_kind,
                            next=r.queued_task_id, drain=round(r.true_drain, 3),
                            drain_est=round(r.drain_est, 3), drain_n=r.drain_n) for r in m.robots],
            'tasks': [dict(id=t.id, x=round(t.x, 1), y=round(t.y, 1), priority=t.priority,
                           status=t.status, work_cost=round(t.work_cost, 1),
                           est=round(t.est_energy, 1), robot=t.assigned_to, kind=t.kind or 'pick',
                           dx=round(t.dx, 1) if t.has_drop else None,
                           dy=round(t.dy, 1) if t.has_drop else None,
                           work_time=round(t.work_time, 1), handoffs=t.handoffs,
                           relocated=t.relocated, root=t.root, leg=t.leg, legs=t.legs)
                      for t in m.tasks],
            **self._layout(m),
            'stats': dict(fleet=m.fleet_size, active=m.active_tasks, completed=m.completed_count,
                          handoffs=m.handoff_count, relays=m.relay_count,
                          avg_battery=round(m.avg_battery, 1),
                          auto_gen=m.auto_gen, speed=round(m.sim_speed, 1)),
        }
        self._routes(m, snap)
        now = time.monotonic()
        with self.lock:
            self.state = snap
            if now - self._last_sample >= 1.0:
                self._last_sample = now
                self.history.append(dict(t=round(now, 1), completed=m.completed_count,
                                         battery=round(m.avg_battery, 1),
                                         handoffs=m.handoff_count, open=m.active_tasks))

    def _layout(self, m: SwarmState) -> dict:
        """Static floor plan (zones, racks, charging stations and their bays), rebuilt only
        when the allocator reports a different layout."""
        key = (m.layout, tuple((b.x, b.y) for b in m.bases))
        if self._plan_key != key:
            lay = Warehouse() if m.layout == 'warehouse' else OpenFloor([(b.x, b.y) for b in m.bases])
            d = lay.describe()
            stations = [dict(id=s['id'], label=s['label'], shape=s['shape'], x=round(s['x'], 1),
                             y=round(s['y'], 1), rect=s.get('rect'),
                             bays=[dict(id=i, x=round(p[0], 1), y=round(p[1], 1))
                                   for i, p in enumerate(s['bays'], 1)])
                        for s in d['stations']]
            self._plan = dict(bases=stations, layout=dict(name=d['name'], zones=d['zones'], racks=d['racks'],
                                                          blocks=d.get('blocks', []), aisles=d.get('aisles', [])))
            self._plan_key, self._lay = key, lay
        return self._plan

    def _routes(self, m: SwarmState, snap: dict) -> None:
        """Add the travel routes the map draws (warehouse: along the aisles): each robot to its
        current target, each transport pickup -> drop-off, each task's end -> nearest charger."""
        lay = self._lay
        r2 = lambda pts: [[round(x, 1), round(y, 1)] for x, y in pts]
        tasks = {t['id']: t for t in snap['tasks']}
        for t in snap['tasks']:
            end = (t['dx'], t['dy']) if t['dx'] is not None else (t['x'], t['y'])
            t['path'] = r2(lay.route((t['x'], t['y']), end)) if t['dx'] is not None else []
            t['home'] = r2(lay.route(end, lay.nearest_bay(*end)[0]))
        for r in snap['robots']:
            t, at = tasks.get(r['task']), (r['x'], r['y'])
            if t and r['state'] in ('EXECUTING', 'CARRYING'):
                goal = (t['dx'], t['dy']) if r['carrying'] and t['dx'] is not None else (t['x'], t['y'])
            elif r['state'] == 'RETURNING':
                goal = lay.nearest_bay(*at)[0]
            else:
                r['path'] = []
                continue
            r['path'] = r2(lay.route(at, goal))
            q = tasks.get(r['next'])                 # task claimed next: from where this one ends
            if t and q:
                end = (t['dx'], t['dy']) if t['dx'] is not None else (t['x'], t['y'])
                r['next_path'] = r2(lay.route(end, (q['x'], q['y'])))

    def _on_event(self, m: SwarmEvent):
        if m.kind == 'completed':
            return  # too chatty for the log; counted in stats
        with self.lock:
            self.events.appendleft({'t': time.strftime('%H:%M:%S', time.localtime(m.stamp.sec)),
                                    'kind': m.kind, 'robot': m.robot_id, 'task': m.task_id,
                                    'text': m.text})

    def snapshot(self):
        with self.lock:
            return {**(self.state or {'robots': [], 'tasks': [], 'bases': [], 'layout': None, 'stats': {}}),
                    'events': list(self.events), 'history': list(self.history),
                    'kinds': self.kinds, 'limits': self.limits, 'build': self.build}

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

    def add_task(self, x, y, priority, work_cost=0.0, kind='pick', dx=None, dy=None):
        has_drop = dx is not None and dy is not None
        req = AddTask.Request(x=float(x), y=float(y), priority=int(priority),
                              work_cost=float(work_cost or 0.0), kind=str(kind or 'pick'),
                              has_drop=has_drop, dx=float(dx) if has_drop else 0.0,
                              dy=float(dy) if has_drop else 0.0)
        res = self._call(self.add_task_cli, req)
        return {'ok': bool(res and res.success), 'task_id': res.task_id if res else -1,
                'message': res.message if res else 'allocator not reachable'}

    def set_autogen(self, enabled):
        res = self._call(self.autogen_cli, SetBool.Request(data=bool(enabled)))
        return {'ok': bool(res and res.success)}

    def set_speed(self, speed):
        self.speed_pub.publish(Float64(data=clamp_speed(speed)))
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
            self.send_header('Cache-Control', 'no-store')    # never show an outdated page or state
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
                                        body.get('work_cost', 0), body.get('kind', 'pick'),
                                        body.get('dx'), body.get('dy'))
                elif self.path == '/api/battery':
                    out = node.set_battery(body['robot_id'], body['battery'])
                elif self.path == '/api/speed':
                    out = node.set_speed(body['speed'])
                elif self.path == '/api/autogen':
                    out = node.set_autogen(body['enabled'])
                else:
                    return self._send(404, b'{}')
                self._send(200, json.dumps(out).encode())
            except (KeyError, ValueError, TypeError) as e:     # missing / malformed fields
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
