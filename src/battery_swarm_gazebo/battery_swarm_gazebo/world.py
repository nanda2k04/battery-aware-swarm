"""Everything the Gazebo run needs, generated from the warehouse layout (core/layout.py), so
the simulated building, the robots' map, the charger database and the dashboard can never
disagree. No ROS imports.

Frames: Gazebo's world frame is the fleet's `map`. Layout units -> metres with S, y flipped
(the layout's y points down, ROS's up):   X = x * S,   Y = (MAP_H - y) * S.
"""
import os
from typing import List, Tuple

import yaml

from battery_swarm.core.layout import BLOCK_A, BLOCK_B, MAP_H, MAP_W, RACK_W, RACK_X, ZONES, Warehouse
from battery_swarm.frames import DOCK_YAW, S, docks, to_map, to_world   # noqa: F401 (re-exported)

RACK_HEIGHT = 2.2
MAP_RES = 0.05               # occupancy grid cell (m)
STAGING = 0.7                # m: docking starts this far in front of the charger
ZONE_RGB = {'storage': (0.86, 0.88, 0.92), 'dock': (0.93, 0.90, 0.80)}


class _NoAliases(yaml.SafeDumper):
    """ROS parameter files may not use YAML anchors/aliases."""
    def ignore_aliases(self, data):
        return True


def _dump(data, path):
    with open(path, 'w') as f:
        yaml.dump(data, f, Dumper=_NoAliases, sort_keys=False)
    return path


def racks() -> List[Tuple[float, float, float, float]]:
    return [(x, y0, x + RACK_W, y1) for y0, y1 in (BLOCK_A, BLOCK_B) for x in RACK_X]


# -- Gazebo world ---------------------------------------------------------------------

def _box(name, cx, cy, sx, sy, sz, rgb, z0=0.0, collide=True):
    r, g, b = rgb
    col = f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>' if collide else ''
    return (f'<model name="{name}"><static>true</static><pose>{cx:.3f} {cy:.3f} {z0 + sz / 2:.3f} 0 0 0</pose>'
            f'<link name="l">{col}<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>'
            f'</link></model>')


def world_sdf() -> str:
    w, h = MAP_W * S, MAP_H * S
    parts = [_box('floor', w / 2, h / 2, w, h, 0.002, (0.78, 0.78, 0.76), collide=False)]
    for i, label, kind, (x0, y0, x1, y1) in ZONES:       # painted floor zones
        (X0, Y0), (X1, Y1) = to_world(x0, y0), to_world(x1, y1)
        parts.append(_box(f'zone_{i}', (X0 + X1) / 2, (Y0 + Y1) / 2, abs(X1 - X0), abs(Y1 - Y0), 0.002,
                          ZONE_RGB[kind], z0=0.002, collide=False))
    t = 0.2
    for name, cx, cy, sx, sy in (('wall_n', w / 2, h + t / 2, w + 2 * t, t), ('wall_s', w / 2, -t / 2, w + 2 * t, t),
                                 ('wall_w', -t / 2, h / 2, t, h), ('wall_e', w + t / 2, h / 2, t, h)):
        parts.append(_box(name, cx, cy, sx, sy, 1.5, (0.6, 0.6, 0.62)))
    for k, (x0, y0, x1, y1) in enumerate(racks()):
        (X0, Y0), (X1, Y1) = to_world(x0, y0), to_world(x1, y1)
        parts.append(_box(f'rack_{k}', (X0 + X1) / 2, (Y0 + Y1) / 2, abs(X1 - X0), abs(Y1 - Y0),
                          RACK_HEIGHT, (0.25, 0.40, 0.65)))
    for d in docks():                                     # charger plate just north of each bay
        X, Y, _ = d['pose']
        parts.append(_box(f'charger_{d["id"]}', X, Y + 0.36, 0.3, 0.06, 0.3, (0.2, 0.75, 0.3), collide=False))
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="warehouse">
    <physics name="p" type="dart"><max_step_size>0.008</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.7 0.7 0.7 1</ambient><background>0.85 0.88 0.92 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -0.9</direction></light>
    <model name="ground"><static>true</static><link name="l"><collision name="c"><geometry><plane>
      <normal>0 0 1</normal><size>80 60</size></plane></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision></link></model>
    <gui fullscreen="0"><camera name="user_camera"><pose>{w / 2} {-h * 0.45} {h * 1.3} 0 0.85 1.5708</pose></camera></gui>
    {''.join(parts)}
  </world>
</sdf>
'''


# -- occupancy map (AMCL and the static costmap layer) --------------------------------

def write_map(directory: str) -> str:
    cols, rows = int(round(MAP_W * S / MAP_RES)), int(round(MAP_H * S / MAP_RES))
    grid = bytearray([254]) * (cols * rows)

    def fill(X0, Y0, X1, Y1):
        c0, c1 = max(0, int(min(X0, X1) / MAP_RES)), min(cols - 1, int(max(X0, X1) / MAP_RES))
        r0 = max(0, rows - 1 - int(max(Y0, Y1) / MAP_RES))
        r1 = min(rows - 1, rows - 1 - int(min(Y0, Y1) / MAP_RES))
        for r in range(r0, r1 + 1):
            grid[r * cols + c0:r * cols + c1 + 1] = bytes([0]) * (c1 - c0 + 1)
    w, h, e = MAP_W * S, MAP_H * S, MAP_RES
    fill(0, 0, w, e); fill(0, h - e, w, h); fill(0, 0, e, h); fill(w - e, 0, w, h)
    for x0, y0, x1, y1 in racks():
        fill(*to_world(x0, y0), *to_world(x1, y1))
    with open(os.path.join(directory, 'warehouse.pgm'), 'wb') as f:
        f.write(f'P5\n{cols} {rows}\n255\n'.encode() + bytes(grid))
    return _dump(dict(image='warehouse.pgm', mode='trinary', resolution=MAP_RES, origin=[0.0, 0.0, 0.0],
                      negate=0, occupied_thresh=0.65, free_thresh=0.25),
                 os.path.join(directory, 'warehouse.yaml'))


# -- per-robot configuration -------------------------------------------------------------

def controllers(i: int) -> dict:
    ns, p = f'/robot_{i}', f'robot_{i}/'
    sim = dict(use_sim_time=True)
    return {
        f'{ns}/controller_manager': dict(ros__parameters=dict(
            update_rate=100, **sim,
            joint_state_broadcaster=dict(type='joint_state_broadcaster/JointStateBroadcaster'),
            diff_drive_controller=dict(type='diff_drive_controller/DiffDriveController'))),
        f'{ns}/diff_drive_controller': dict(ros__parameters=dict(
            **sim, left_wheel_names=[f'{p}left_wheel_joint'], right_wheel_names=[f'{p}right_wheel_joint'],
            wheel_separation=0.44, wheel_radius=0.075, publish_rate=50.0,
            odom_frame_id=f'{p}odom', base_frame_id=f'{p}base_footprint', enable_odom_tf=False,
            tf_frame_prefix_enable=False,     # frames are already robot_N/...: no second prefix
            pose_covariance_diagonal=[0.001, 0.001, 0.001, 0.001, 0.001, 0.01],
            twist_covariance_diagonal=[0.001, 0.001, 0.001, 0.001, 0.001, 0.01],
            cmd_vel_timeout=0.5, position_feedback=True,
            **{'linear.x.max_velocity': 1.0, 'linear.x.min_velocity': -0.5,
               'linear.x.max_acceleration': 1.0, 'linear.x.min_acceleration': -1.5,
               'angular.z.max_velocity': 2.0, 'angular.z.min_velocity': -2.0,
               'angular.z.max_acceleration': 3.0, 'angular.z.min_acceleration': -3.0})),
    }


def ekf(i: int) -> dict:
    """Wheel odometry + IMU yaw rate -> odom -> base_footprint (robot_localization), as on hardware."""
    ns, p = f'/robot_{i}', f'robot_{i}/'
    F, T = False, True
    return {f'{ns}/ekf_filter_node': dict(ros__parameters=dict(
        use_sim_time=True, frequency=30.0, two_d_mode=True, publish_tf=True,
        map_frame='map', odom_frame=f'{p}odom', base_link_frame=f'{p}base_footprint', world_frame=f'{p}odom',
        odom0=f'{ns}/diff_drive_controller/odom',
        odom0_config=[F, F, F, F, F, F, T, T, F, F, F, T, F, F, F],
        imu0=f'{ns}/imu',
        imu0_config=[F, F, F, F, F, F, F, F, F, F, F, T, F, F, F],
        imu0_remove_gravitational_acceleration=True))}


def nav2(i: int, start: Tuple[float, float]) -> dict:
    """AMCL + the Nav2 servers + docking for robot i, sized for a 0.62 m robot in 2 m aisles."""
    ns, p = f'/robot_{i}', f'robot_{i}/'
    base, odom = f'{p}base_footprint', f'{p}odom'
    X, Y = to_world(*start)
    scan = dict(topic=f'{ns}/scan', data_type='LaserScan', marking=True, clearing=True,
                max_obstacle_range=4.0, raytrace_max_range=5.0, obstacle_max_range=4.0,
                raytrace_min_range=0.0, obstacle_min_range=0.0)
    inflation = dict(plugin='nav2_costmap_2d::InflationLayer', inflation_radius=0.5, cost_scaling_factor=4.0)
    obstacle = dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True, observation_sources='scan', scan=scan)
    costmap = dict(robot_base_frame=base, robot_radius=0.32, resolution=0.05, transform_tolerance=0.5,
                   always_send_full_costmap=True)

    def P(**kw):
        return dict(ros__parameters=dict(use_sim_time=True, **kw))
    stamped = dict(enable_stamped_cmd_vel=True)
    return {
        f'{ns}/amcl': P(
            base_frame_id=base, odom_frame_id=odom, global_frame_id='map', scan_topic=f'{ns}/scan',
            robot_model_type='nav2_amcl::DifferentialMotionModel', laser_model_type='likelihood_field',
            max_beams=60, min_particles=300, max_particles=1500, update_min_d=0.15, update_min_a=0.15,
            laser_max_range=12.0, laser_min_range=0.35, tf_broadcast=True, transform_tolerance=0.5,
            alpha1=0.1, alpha2=0.1, alpha3=0.1, alpha4=0.1, alpha5=0.1,
            set_initial_pose=True, initial_pose=dict(x=X, y=Y, z=0.0, yaw=DOCK_YAW),
            map_topic='/map', first_map_only=True),
        f'{ns}/bt_navigator': P(
            global_frame='map', robot_base_frame=base, odom_topic=f'{ns}/odometry/filtered',
            bt_loop_duration=10, default_server_timeout=20, wait_for_service_timeout=1000,
            action_server_result_timeout=900.0, navigators=['navigate_to_pose', 'navigate_through_poses'],
            navigate_to_pose=dict(plugin='nav2_bt_navigator::NavigateToPoseNavigator'),
            navigate_through_poses=dict(plugin='nav2_bt_navigator::NavigateThroughPosesNavigator'),
            error_code_names=['compute_path_error_code', 'follow_path_error_code']),
        f'{ns}/controller_server': P(
            **stamped, controller_frequency=10.0, costmap_update_timeout=0.3, failure_tolerance=0.5,
            odom_topic=f'{ns}/odometry/filtered',
            min_x_velocity_threshold=0.001, min_y_velocity_threshold=0.5, min_theta_velocity_threshold=0.001,
            progress_checker_plugins=['progress_checker'], goal_checker_plugins=['general_goal_checker'],
            controller_plugins=['FollowPath'],
            progress_checker=dict(plugin='nav2_controller::SimpleProgressChecker',
                                  required_movement_radius=0.3, movement_time_allowance=20.0),
            general_goal_checker=dict(plugin='nav2_controller::SimpleGoalChecker', stateful=True,
                                      xy_goal_tolerance=0.2, yaw_goal_tolerance=6.28),
            FollowPath=dict(
                plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                desired_linear_vel=1.0, lookahead_dist=0.7, min_lookahead_dist=0.35, max_lookahead_dist=1.0,
                lookahead_time=1.5, use_velocity_scaled_lookahead_dist=True, transform_tolerance=0.5,
                use_rotate_to_heading=True, rotate_to_heading_min_angle=0.785, rotate_to_heading_angular_vel=1.5,
                max_angular_accel=3.0, use_collision_detection=True, max_allowed_time_to_collision_up_to_carrot=1.0,
                use_regulated_linear_velocity_scaling=True, use_cost_regulated_linear_velocity_scaling=False,
                regulated_linear_scaling_min_radius=0.9, regulated_linear_scaling_min_speed=0.25,
                allow_reversing=False, approach_velocity_scaling_dist=0.6, min_approach_linear_velocity=0.05)),
        f'{ns}/local_costmap/local_costmap': P(
            **costmap, global_frame=odom, rolling_window=True, width=4, height=4, update_frequency=5.0,
            publish_frequency=2.0, plugins=['obstacle_layer', 'inflation_layer'],
            obstacle_layer=obstacle, inflation_layer=inflation),
        f'{ns}/global_costmap/global_costmap': P(
            **costmap, global_frame='map', update_frequency=1.0, publish_frequency=1.0, track_unknown_space=False,
            plugins=['static_layer', 'obstacle_layer', 'inflation_layer'],
            static_layer=dict(plugin='nav2_costmap_2d::StaticLayer', map_topic='/map', map_subscribe_transient_local=True),
            obstacle_layer=obstacle, inflation_layer=inflation),
        f'{ns}/planner_server': P(
            expected_planner_frequency=5.0, costmap_update_timeout=1.0, planner_plugins=['GridBased'],
            GridBased=dict(plugin='nav2_navfn_planner::NavfnPlanner', tolerance=0.3, use_astar=True, allow_unknown=True)),
        f'{ns}/behavior_server': P(
            **stamped, local_costmap_topic='local_costmap/costmap_raw', global_costmap_topic='global_costmap/costmap_raw',
            local_footprint_topic='local_costmap/published_footprint', global_footprint_topic='global_costmap/published_footprint',
            cycle_frequency=10.0, behavior_plugins=['spin', 'backup', 'wait'],
            spin=dict(plugin='nav2_behaviors::Spin'), backup=dict(plugin='nav2_behaviors::BackUp'),
            wait=dict(plugin='nav2_behaviors::Wait'),
            local_frame=odom, global_frame='map', robot_base_frame=base, transform_tolerance=0.5,
            simulate_ahead_time=2.0, max_rotational_vel=1.5, min_rotational_vel=0.4, rotational_acc_lim=3.0),
        f'{ns}/velocity_smoother': P(
            **stamped, smoothing_frequency=20.0, scale_velocities=False, feedback='OPEN_LOOP',
            max_velocity=[1.0, 0.0, 2.0], min_velocity=[-0.5, 0.0, -2.0],
            max_accel=[1.0, 0.0, 3.0], max_decel=[-1.5, 0.0, -3.0], deadband_velocity=[0.0, 0.0, 0.0],
            velocity_timeout=1.0, odom_topic=f'{ns}/odometry/filtered'),
        f'{ns}/collision_monitor': P(
            **stamped, base_frame_id=base, odom_frame_id=odom, transform_tolerance=0.3, source_timeout=1.0,
            cmd_vel_in_topic='cmd_vel_smoothed', cmd_vel_out_topic='diff_drive_controller/cmd_vel',
            state_topic='collision_monitor_state', stop_pub_timeout=2.0,
            # direction-aware: stops only what would hit something within 1.2 s, so a robot
            # parked nose-in at a charger can still back out (a stop circle would freeze it)
            polygons=['FootprintApproach'],
            FootprintApproach=dict(type='polygon', action_type='approach',
                                   footprint_topic='local_costmap/published_footprint',
                                   time_before_collision=1.2, simulation_time_step=0.1,
                                   min_points=6, visualize=False, enabled=True),
            observation_sources=['scan'], scan=dict(type='scan', topic=f'{ns}/scan', enabled=True)),
        f'{ns}/docking_server': P(
            **stamped, controller_frequency=20.0, initial_perception_timeout=1.0, wait_charge_timeout=10.0,
            dock_approach_timeout=30.0, undock_linear_tolerance=0.05, undock_angular_tolerance=0.1,
            max_retries=2, base_frame=base, fixed_frame=odom, dock_backwards=False,
            dock_prestaging_tolerance=0.5, dock_plugins=['charging_dock'],
            charging_dock=dict(plugin='opennav_docking::SimpleChargingDock', docking_threshold=0.06,
                               staging_x_offset=-STAGING, use_external_detection_pose=True,
                               # the detector publishes the dock pose itself: no tag-mount offsets
                               external_detection_timeout=1.0, external_detection_translation_x=0.0,
                               external_detection_translation_y=0.0, external_detection_rotation_yaw=0.0,
                               external_detection_rotation_pitch=0.0, external_detection_rotation_roll=0.0,
                               filter_coef=0.1,
                               use_battery_status=True, use_stall_detection=False, charging_threshold=0.5),
            docks=[d['id'] for d in docks()],
            **{d['id']: dict(type='charging_dock', frame='map', pose=d['pose']) for d in docks()},
            controller=dict(k_phi=3.0, k_delta=2.0, v_linear_min=0.1, v_linear_max=0.25)),
    }


NAV2_NODES = (  # (package, executable, node name)
    ('nav2_controller', 'controller_server', 'controller_server'), ('nav2_planner', 'planner_server', 'planner_server'),
    ('nav2_behaviors', 'behavior_server', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
    ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother'),
    ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
    ('opennav_docking', 'opennav_docking', 'docking_server'), ('nav2_amcl', 'amcl', 'amcl'))


def bridge(n: int) -> list:
    out = [dict(ros_topic_name='/clock', gz_topic_name='/clock', ros_type_name='rosgraph_msgs/msg/Clock',
                gz_type_name='gz.msgs.Clock', direction='GZ_TO_ROS')]
    for i in range(1, n + 1):
        ns = f'/robot_{i}'
        out += [dict(ros_topic_name=f'{ns}/scan', gz_topic_name=f'{ns}/scan', ros_type_name='sensor_msgs/msg/LaserScan',
                     gz_type_name='gz.msgs.LaserScan', direction='GZ_TO_ROS'),
                dict(ros_topic_name=f'{ns}/imu', gz_topic_name=f'{ns}/imu', ros_type_name='sensor_msgs/msg/Imu',
                     gz_type_name='gz.msgs.IMU', direction='GZ_TO_ROS'),
                dict(ros_topic_name=f'{ns}/ground_truth', gz_topic_name=f'{ns}/ground_truth',
                     ros_type_name='nav_msgs/msg/Odometry', gz_type_name='gz.msgs.Odometry', direction='GZ_TO_ROS')]
    return out


def write_run_files(directory: str, n: int) -> dict:
    """World, map, bridge and per-robot controller/EKF/Nav2 files for an n-robot run."""
    os.makedirs(directory, exist_ok=True)
    floor = Warehouse()
    paths = dict(world=os.path.join(directory, 'warehouse.sdf'), map=write_map(directory),
                 bridge=_dump(bridge(n), os.path.join(directory, 'bridge.yaml')), robots=[])
    with open(paths['world'], 'w') as f:
        f.write(world_sdf())
    for i in range(1, n + 1):
        start = floor.start_bay(i - 1)
        paths['robots'].append(dict(
            id=i, start=start, pose=to_world(*start),
            controllers=_dump(controllers(i), os.path.join(directory, f'controllers_{i}.yaml')),
            ekf=_dump(ekf(i), os.path.join(directory, f'ekf_{i}.yaml')),
            nav2=_dump(nav2(i, start), os.path.join(directory, f'nav2_{i}.yaml'))))
    return paths
