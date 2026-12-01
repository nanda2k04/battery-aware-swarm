"""Battery-aware warehouse fleet in Gazebo Harmonic, each robot running a real-robot stack.

    ros2 launch battery_swarm_gazebo sim.launch.py robots:=6 gui:=true

Per robot (namespace robot_N): URDF -> robot_state_publisher, spawned into Gazebo; wheels
through ros2_control (diff_drive_controller); EKF (wheel odometry + IMU); AMCL on the map;
Nav2 (planner, Regulated Pure Pursuit, behaviours, BT navigator, velocity smoother, collision
monitor, docking server); the BMS emulator; and the robot agent (battery_swarm robot_node,
backend nav2) -- the same agent a real robot would run. Shared: Gazebo, the bridge, the map
server, the allocator and the dashboard. Everything runs on Gazebo's clock.

About 6 robots fit a 16 GB machine (each robot's stack is ~12 processes).
"""
import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable,
                            TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from battery_swarm.ros_params import parse_overrides
from battery_swarm_gazebo.world import DOCK_YAW, NAV2_NODES, write_run_files

CYCLONE = ('<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex>'
           '<MaxAutoParticipantIndex>500</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>')
CMD_VEL_NAV = [('cmd_vel', 'cmd_vel_nav')]   # controller, behaviours, docking -> smoother -> monitor -> wheels


def _robot(r, urdf, over, sim):
    i, (X, Y) = r['id'], r['pose']
    ns = f'robot_{i}'
    # one TF tree per robot (Nav2's multi-robot practice): no listener processes other robots' frames
    tf = [('/tf', f'/{ns}/tf'), ('/tf_static', f'/{ns}/tf_static')]
    description = xacro.process_file(urdf, mappings=dict(
        prefix=f'{ns}/', namespace=f'/{ns}', controllers=r['controllers'])).toxml()
    spawn = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns, output='log',
             parameters=[{'robot_description': description, **sim}], remappings=tf),
        Node(package='ros_gz_sim', executable='create', output='log',
             arguments=['-name', ns, '-topic', f'/{ns}/robot_description',
                        '-x', f'{X:.3f}', '-y', f'{Y:.3f}', '-z', '0.02', '-Y', f'{DOCK_YAW:.4f}']),
    ]
    controllers = [
        Node(package='controller_manager', executable='spawner', output='log',
             arguments=[c, '-c', f'/{ns}/controller_manager', '--controller-manager-timeout', '120',
                        '--switch-timeout', '60'],
             parameters=[sim])
        for c in ('joint_state_broadcaster', 'diff_drive_controller')]
    stack = [Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', namespace=ns,
                  output='log', parameters=[r['ekf']], remappings=tf)]
    for pkg, exe, name in NAV2_NODES:
        stack.append(Node(package=pkg, executable=exe, name=name, namespace=ns, output='log',
                          parameters=[r['nav2']],
                          remappings=tf + (CMD_VEL_NAV if name in ('controller_server', 'behavior_server',
                                                                   'docking_server', 'velocity_smoother') else [])))
    stack += [
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager',
             namespace=ns, output='log',
             parameters=[{'autostart': True, 'bond_timeout': 20.0, **sim,
                          'node_names': ['amcl'] + [name for _, _, name in NAV2_NODES if name != 'amcl']}]),
        Node(package='battery_swarm_gazebo', executable='bms_emulator', name='bms', namespace=ns, output='log',
             parameters=[{'robot_id': i, **over, **sim}]),
        Node(package='battery_swarm_gazebo', executable='dock_detector', name='dock_detector', namespace=ns,
             output='log', parameters=[{'robot_id': i, **sim}]),
        Node(package='battery_swarm', executable='robot_node', name=ns, output='log', remappings=tf,
             parameters=[{'robot_id': i, 'start_x': r['start'][0], 'start_y': r['start'][1],
                          'backend': 'nav2', **over, **sim}]),
    ]
    return spawn, controllers, stack


def _build(context, *_):
    def arg(k):
        return LaunchConfiguration(k).perform(context)
    n, gui = int(arg('robots')), arg('gui').lower() == 'true'
    over, sim = parse_overrides(arg('swarm_params')), {'use_sim_time': True}
    paths = write_run_files(tempfile.mkdtemp(prefix='battery_swarm_gz_'), n)
    urdf = os.path.join(get_package_share_directory('battery_swarm_gazebo'), 'urdf', 'amr.urdf.xacro')

    actions = []
    # Cyclone DDS when installed (Nav2's recommendation for multi-robot): with Fast DDS's default
    # discovery a lifecycle reply can be lost while ~80 nodes start, and Nav2 then never activates.
    if os.path.exists('/opt/ros/jazzy/lib/librmw_cyclonedds_cpp.so') and 'RMW_IMPLEMENTATION' not in os.environ:
        actions.append(SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'))
    if 'CYCLONEDDS_URI' not in os.environ:     # ~80 ROS processes on one host: room for all participants
        actions.append(SetEnvironmentVariable('CYCLONEDDS_URI', CYCLONE))
    actions += [
        ExecuteProcess(cmd=['gz', 'sim', '-r', paths['world']] + ([] if gui else ['-s', '--headless-rendering']),
                       output='log'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='log',
             parameters=[{'config_file': paths['bridge'], **sim}]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='log',
             parameters=[{'yaml_filename': paths['map'], 'topic_name': 'map', 'frame_id': 'map', **sim}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             output='log', parameters=[{'autostart': True, 'node_names': ['map_server'], **sim}]),
        Node(package='battery_swarm', executable='allocator_node', name='allocator', output='screen',
             parameters=[{'auto_gen_rate': float(arg('auto_gen_rate')), 'state_file': arg('state_file'),
                          **over, **sim}]),
        Node(package='battery_swarm', executable='dashboard_node', name='dashboard', output='screen',
             parameters=[{'port': int(arg('port')), 'sim_speed': 1.0, **over, **sim}]),
    ]
    spawn, controllers, stacks = [], [], []
    for r in paths['robots']:
        s, c, k = _robot(r, urdf, over, sim)
        spawn += s
        controllers += c
        stacks += k
    actions += [TimerAction(period=3.0, actions=spawn),                 # Gazebo up
                TimerAction(period=6.0, actions=controllers),           # robots spawned
                TimerAction(period=float(arg('stack_delay')), actions=stacks)]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='6', description='robots (6 fits a 16 GB machine)'),
        DeclareLaunchArgument('gui', default_value='true', description='show the Gazebo window'),
        DeclareLaunchArgument('port', default_value='8080', description='dashboard port'),
        DeclareLaunchArgument('auto_gen_rate', default_value='0.15',
                              description='tasks per second (about 2/3 of what 6 robots can do)'),
        DeclareLaunchArgument('swarm_params', default_value='',
                              description="SwarmConfig overrides, e.g. 'risk_method=1,drain_spike_prob=0.05'"),
        DeclareLaunchArgument('state_file', default_value='', description='allocator state file'),
        DeclareLaunchArgument('stack_delay', default_value='10.0',
                              description='s before localization, Nav2, BMS and agents start'),
        OpaqueFunction(function=_build),
    ])
