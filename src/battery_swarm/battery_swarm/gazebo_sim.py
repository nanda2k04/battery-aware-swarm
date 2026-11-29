"""Files for the Gazebo + Nav2 run: world (SDF), occupancy map (for Nav2's map_server),
ros_gz_bridge config, and one Nav2 parameter file per robot. No ROS imports.

Frames: Gazebo's world frame is Nav2's `map`. Map units -> metres with M_PER_UNIT, and
y is flipped (the dashboard draws y down; Gazebo/ROS use y up):
    X = x * s,  Y = (H - y) * s
"""
import os
from typing import List, Tuple

import yaml

from .core.config import DEFAULT_BASES, SwarmConfig
from .core.energy import BAYS_PER_BASE, bay_point
from .core.layout import M_PER_UNIT, WAREHOUSE_SHELVES

CFG = SwarmConfig()
W, H, S = CFG.map_width, CFG.map_height, M_PER_UNIT
ROBOT_R = 0.20                 # m: Gazebo body radius (Nav2 footprint below adds a little)
LIDAR_Z = 0.15                 # m above the floor, inside the other robots' height: they see each other
SHELF_HEIGHT = 2.0
MAP_RES = 0.05                 # m per occupancy cell
class _NoAliases(yaml.SafeDumper):
    """ROS params files may not use YAML anchors/aliases: write shared dicts out in full."""
    def ignore_aliases(self, data):
        return True


COLORS = ((0.20, 0.45, 0.85), (0.90, 0.45, 0.10), (0.15, 0.65, 0.35), (0.75, 0.20, 0.55),
          (0.55, 0.45, 0.85), (0.10, 0.65, 0.70), (0.80, 0.70, 0.10), (0.85, 0.25, 0.25))


def to_world(x: float, y: float) -> Tuple[float, float]:
    return x * S, (H - y) * S


def to_map(X: float, Y: float) -> Tuple[float, float]:
    return X / S, H - Y / S


def start_poses(n: int) -> List[Tuple[float, float]]:
    """Map-unit start points: robot i parked in its own bay (same rule as the kinematic launch)."""
    return [bay_point(DEFAULT_BASES[i % len(DEFAULT_BASES)], i + 1) for i in range(n)]


# -- world -------------------------------------------------------------------------

def _box(name: str, cx: float, cy: float, sx: float, sy: float, sz: float, rgb, collide=True) -> str:
    col = (f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
           if collide else '')
    r, g, b = rgb
    return (f'<model name="{name}"><static>true</static><pose>{cx} {cy} {sz / 2} 0 0 0</pose>'
            f'<link name="l">{col}<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box>'
            f'</geometry><material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'</material></visual></link></model>')


def _disc(name: str, cx: float, cy: float, radius: float, rgb, z=0.002) -> str:
    r, g, b = rgb
    return (f'<model name="{name}"><static>true</static><pose>{cx} {cy} {z} 0 0 0</pose><link name="l">'
            f'<visual name="v"><geometry><cylinder><radius>{radius}</radius><length>0.002</length>'
            f'</cylinder></geometry><material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1'
            f'</diffuse></material></visual></link></model>')


def _robot(i: int, X: float, Y: float) -> str:
    name, (r, g, b) = f'robot_{i}', COLORS[(i - 1) % len(COLORS)]
    return f'''
    <model name="{name}">
      <pose>{X:.3f} {Y:.3f} 0 0 0 0</pose>
      <link name="base_link">
        <pose>0 0 0.125 0 0 0</pose>
        <inertial><mass>25</mass><inertia><ixx>0.4</ixx><iyy>0.4</iyy><izz>0.5</izz></inertia></inertial>
        <collision name="c"><geometry><cylinder><radius>{ROBOT_R}</radius><length>0.25</length></cylinder></geometry>
          <surface><friction><ode><mu>0.1</mu><mu2>0.1</mu2></ode></friction></surface></collision>
        <visual name="body"><geometry><cylinder><radius>{ROBOT_R}</radius><length>0.25</length></cylinder></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
        <visual name="nose"><pose>{ROBOT_R * 0.7} 0 0.13 0 0 0</pose><geometry><box><size>0.08 0.08 0.02</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
        <sensor name="lidar" type="gpu_lidar">
          <pose>0 0 {LIDAR_Z - 0.125:.3f} 0 0 0</pose>
          <topic>/model/{name}/scan</topic>
          <gz_frame_id>{name}/lidar_link</gz_frame_id>
          <update_rate>10</update_rate>
          <ray><scan><horizontal><samples>180</samples><resolution>1</resolution>
            <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
            <range><min>{ROBOT_R + 0.05}</min><max>6.0</max><resolution>0.01</resolution></range></ray>
          <always_on>1</always_on><visualize>false</visualize>
        </sensor>
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_frame>{name}/odom</odom_frame>
        <robot_base_frame>{name}/base_link</robot_base_frame>
        <odom_publish_frequency>30</odom_publish_frequency>
        <dimensions>2</dimensions>
      </plugin>
    </model>'''


def world_sdf(n: int) -> str:
    parts = []
    w, h = W * S, H * S
    parts.append(_box('floor', w / 2, h / 2, w + 2, h + 2, 0.001, (0.82, 0.82, 0.80), collide=False))
    t = 0.2
    for name, cx, cy, sx, sy in (('wall_s', w / 2, -t / 2, w + 2 * t, t), ('wall_n', w / 2, h + t / 2, w + 2 * t, t),
                                 ('wall_w', -t / 2, h / 2, t, h), ('wall_e', w + t / 2, h / 2, t, h)):
        parts.append(_box(name, cx, cy, sx, sy, 1.0, (0.55, 0.55, 0.58)))
    for k, (x0, y0, x1, y1) in enumerate(WAREHOUSE_SHELVES):
        (X0, Y0), (X1, Y1) = to_world(x0, y0), to_world(x1, y1)
        parts.append(_box(f'shelf_{k}', (X0 + X1) / 2, (Y0 + Y1) / 2, abs(X1 - X0), abs(Y1 - Y0),
                          SHELF_HEIGHT, (0.30, 0.42, 0.62)))
    for b, base in enumerate(DEFAULT_BASES):
        X, Y = to_world(*base)
        parts.append(_disc(f'pad_{b}', X, Y, 100 * S, (0.95, 0.85, 0.45)))
        for i in range(1, BAYS_PER_BASE + 1):
            bx, by = to_world(*bay_point(base, i))
            parts.append(_disc(f'bay_{b}_{i}', bx, by, 0.12, (0.35, 0.35, 0.35), z=0.004))
    for i, (x, y) in enumerate(start_poses(n), start=1):
        parts.append(_robot(i, *to_world(x, y)))
    cam = f'{w / 2} {-h * 0.55} {h * 1.25} 0 0.85 1.5708'
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="warehouse">
    <physics name="fast" type="dart"><max_step_size>0.01</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.85 0.88 0.92 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -0.9</direction></light>
    <model name="ground"><static>true</static><link name="l"><collision name="c"><geometry><plane>
      <normal>0 0 1</normal><size>60 40</size></plane></geometry></collision></link></model>
    <gui fullscreen="0"><camera name="user_camera"><pose>{cam}</pose></camera></gui>
    {''.join(parts)}
  </world>
</sdf>
'''


# -- occupancy map for Nav2 -------------------------------------------------------

def write_map(directory: str) -> str:
    """PGM + YAML of walls and shelves; origin at Gazebo's (0, 0). Returns the YAML path."""
    cols, rows = int(round(W * S / MAP_RES)), int(round(H * S / MAP_RES))
    grid = bytearray([254]) * (cols * rows)                 # free

    def fill(X0, Y0, X1, Y1):
        for r in range(rows):
            Y = (rows - 1 - r + 0.5) * MAP_RES              # PGM row 0 is the top (largest Y)
            if not (min(Y0, Y1) <= Y <= max(Y0, Y1)):
                continue
            for c in range(cols):
                X = (c + 0.5) * MAP_RES
                if min(X0, X1) <= X <= max(X0, X1):
                    grid[r * cols + c] = 0
    edge = MAP_RES
    fill(0, 0, W * S, edge); fill(0, H * S - edge, W * S, H * S)
    fill(0, 0, edge, H * S); fill(W * S - edge, 0, W * S, H * S)
    for x0, y0, x1, y1 in WAREHOUSE_SHELVES:
        fill(*to_world(x0, y0), *to_world(x1, y1))
    pgm = os.path.join(directory, 'warehouse.pgm')
    with open(pgm, 'wb') as f:
        f.write(f'P5\n{cols} {rows}\n255\n'.encode() + bytes(grid))
    meta = os.path.join(directory, 'warehouse.yaml')
    with open(meta, 'w') as f:
        yaml.safe_dump(dict(image='warehouse.pgm', mode='trinary', resolution=MAP_RES,
                            origin=[0.0, 0.0, 0.0], negate=0, occupied_thresh=0.65,
                            free_thresh=0.25), f)
    return meta


# -- ros_gz_bridge ----------------------------------------------------------------

def bridge_config(n: int) -> list:
    out = [dict(ros_topic_name='/clock', gz_topic_name='/clock', ros_type_name='rosgraph_msgs/msg/Clock',
                gz_type_name='gz.msgs.Clock', direction='GZ_TO_ROS')]
    for i in range(1, n + 1):
        m, ns = f'/model/robot_{i}', f'/robot_{i}'
        out += [
            dict(ros_topic_name=f'{ns}/cmd_vel', gz_topic_name=f'{m}/cmd_vel',
                 ros_type_name='geometry_msgs/msg/Twist', gz_type_name='gz.msgs.Twist', direction='ROS_TO_GZ'),
            dict(ros_topic_name=f'{ns}/odom', gz_topic_name=f'{m}/odometry',
                 ros_type_name='nav_msgs/msg/Odometry', gz_type_name='gz.msgs.Odometry', direction='GZ_TO_ROS'),
            dict(ros_topic_name=f'{ns}/scan', gz_topic_name=f'{m}/scan',
                 ros_type_name='sensor_msgs/msg/LaserScan', gz_type_name='gz.msgs.LaserScan', direction='GZ_TO_ROS'),
            dict(ros_topic_name='/tf', gz_topic_name=f'{m}/pose',
                 ros_type_name='tf2_msgs/msg/TFMessage', gz_type_name='gz.msgs.Pose_V', direction='GZ_TO_ROS'),
        ]
    return out


# -- Nav2 parameters, one file per robot --------------------------------------------

def nav2_params(i: int) -> dict:
    """Planner + Regulated Pure Pursuit controller + behaviours + BT navigator for robot i,
    with costmaps sized for 0.4 m robots in 1.4 m aisles. Kept light to fit several robots."""
    ns, base, odom = f'/robot_{i}', f'robot_{i}/base_link', f'robot_{i}/odom'
    scan = dict(topic=f'{ns}/scan', data_type='LaserScan', marking=True, clearing=True,
                max_obstacle_range=3.0, raytrace_max_range=4.0, obstacle_max_range=3.0,
                raytrace_min_range=0.0, obstacle_min_range=0.0)
    inflation = dict(plugin='nav2_costmap_2d::InflationLayer', inflation_radius=0.45, cost_scaling_factor=4.0)
    obstacle = dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True, observation_sources='scan', scan=scan)
    costmap = dict(robot_base_frame=base, robot_radius=0.22, resolution=0.05,
                   transform_tolerance=0.3, always_send_full_costmap=True)

    def p(**kw):
        return dict(ros__parameters=dict(use_sim_time=True, **kw))
    return {
        f'{ns}/bt_navigator': p(
            global_frame='map', robot_base_frame=base, odom_topic=f'{ns}/odom', bt_loop_duration=10,
            default_server_timeout=20, wait_for_service_timeout=1000, action_server_result_timeout=900.0,
            navigators=['navigate_to_pose', 'navigate_through_poses'],
            navigate_to_pose=dict(plugin='nav2_bt_navigator::NavigateToPoseNavigator'),
            navigate_through_poses=dict(plugin='nav2_bt_navigator::NavigateThroughPosesNavigator'),
            error_code_names=['compute_path_error_code', 'follow_path_error_code']),
        f'{ns}/controller_server': p(
            controller_frequency=10.0, costmap_update_timeout=0.3, failure_tolerance=0.5,
            min_x_velocity_threshold=0.001, min_y_velocity_threshold=0.5, min_theta_velocity_threshold=0.001,
            odom_topic=f'{ns}/odom',
            progress_checker_plugins=['progress_checker'], goal_checker_plugins=['general_goal_checker'],
            controller_plugins=['FollowPath'],
            progress_checker=dict(plugin='nav2_controller::SimpleProgressChecker',
                                  required_movement_radius=0.3, movement_time_allowance=15.0),
            general_goal_checker=dict(plugin='nav2_controller::SimpleGoalChecker', stateful=True,
                                      xy_goal_tolerance=0.15, yaw_goal_tolerance=6.28),
            FollowPath=dict(
                plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                desired_linear_vel=0.8, lookahead_dist=0.6, min_lookahead_dist=0.3, max_lookahead_dist=0.9,
                lookahead_time=1.5, use_velocity_scaled_lookahead_dist=False, transform_tolerance=0.3,
                use_rotate_to_heading=True, rotate_to_heading_min_angle=0.785,
                rotate_to_heading_angular_vel=1.8, max_angular_accel=3.2,
                use_collision_detection=True, max_allowed_time_to_collision_up_to_carrot=1.0,
                use_regulated_linear_velocity_scaling=True, use_cost_regulated_linear_velocity_scaling=False,
                regulated_linear_scaling_min_radius=0.9, regulated_linear_scaling_min_speed=0.25,
                allow_reversing=False, approach_velocity_scaling_dist=0.6,
                min_approach_linear_velocity=0.05)),
        f'{ns}/local_costmap/local_costmap': p(
            **costmap, global_frame=odom, rolling_window=True, width=4, height=4, update_frequency=5.0,
            publish_frequency=2.0, plugins=['obstacle_layer', 'inflation_layer'],
            obstacle_layer=obstacle, inflation_layer=inflation),
        f'{ns}/global_costmap/global_costmap': p(
            **costmap, global_frame='map', update_frequency=1.0, publish_frequency=1.0,
            track_unknown_space=False, plugins=['static_layer', 'obstacle_layer', 'inflation_layer'],
            static_layer=dict(plugin='nav2_costmap_2d::StaticLayer', map_topic='/map',
                              map_subscribe_transient_local=True),
            obstacle_layer=obstacle, inflation_layer=inflation),
        f'{ns}/planner_server': p(
            expected_planner_frequency=5.0, costmap_update_timeout=1.0, planner_plugins=['GridBased'],
            GridBased=dict(plugin='nav2_navfn_planner::NavfnPlanner', tolerance=0.3, use_astar=True,
                           allow_unknown=True)),
        f'{ns}/behavior_server': p(
            local_costmap_topic='local_costmap/costmap_raw', global_costmap_topic='global_costmap/costmap_raw',
            local_footprint_topic='local_costmap/published_footprint',
            global_footprint_topic='global_costmap/published_footprint',
            cycle_frequency=10.0, behavior_plugins=['spin', 'backup', 'wait'],
            spin=dict(plugin='nav2_behaviors::Spin'), backup=dict(plugin='nav2_behaviors::BackUp'),
            wait=dict(plugin='nav2_behaviors::Wait'),
            local_frame=odom, global_frame='map', robot_base_frame=base, transform_tolerance=0.3,
            simulate_ahead_time=2.0, max_rotational_vel=1.5, min_rotational_vel=0.4, rotational_acc_lim=3.2),
    }


def write_run_files(directory: str, n: int) -> dict:
    """Write everything for an n-robot run into `directory`; returns the paths."""
    os.makedirs(directory, exist_ok=True)
    paths = dict(world=os.path.join(directory, 'warehouse.sdf'), map=write_map(directory),
                 bridge=os.path.join(directory, 'bridge.yaml'), nav2=[])
    with open(paths['world'], 'w') as f:
        f.write(world_sdf(n))
    with open(paths['bridge'], 'w') as f:
        yaml.dump(bridge_config(n), f, Dumper=_NoAliases)
    for i in range(1, n + 1):
        path = os.path.join(directory, f'nav2_robot_{i}.yaml')
        with open(path, 'w') as f:
            yaml.dump(nav2_params(i), f, Dumper=_NoAliases, sort_keys=False)
        paths['nav2'].append(path)
    return paths
