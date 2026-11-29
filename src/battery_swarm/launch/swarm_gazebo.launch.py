"""Battery-aware swarm in Gazebo (Harmonic) with a full Nav2 stack per robot.

    ros2 launch battery_swarm swarm_gazebo.launch.py robots:=6 gui:=true

Starts: Gazebo (warehouse world with shelves, charging pads and bays; one cylinder robot
per id with a GPU lidar), ros_gz_bridge, one shared map_server, and per robot a Nav2
stack (planner, Regulated Pure Pursuit controller, behaviours, BT navigator). The
allocator, dashboard and robot nodes are the same as the kinematic launch; robot nodes
use the 'nav2' backend: Nav2 drives, the real pose comes from Gazebo, and battery is
charged for the path actually driven. Everything runs on Gazebo's clock (use_sim_time).

Sizing: each robot's Nav2 is ~5 processes (~300 MB). 6 robots fit comfortably in 16 GB;
use gui:=false for experiments (headless, rendering only for the lidars).
"""
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from battery_swarm.core.config import DEFAULT_BASES
from battery_swarm.gazebo_sim import start_poses, write_run_files
from battery_swarm.ros_params import parse_overrides

NAV2_NODES = (('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'),
              ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator'))


def _build(context, *_):
    def arg(k):
        return LaunchConfiguration(k).perform(context)
    n, gui = int(arg('robots')), arg('gui').lower() == 'true'
    paths = write_run_files(tempfile.mkdtemp(prefix='battery_swarm_gz_'), n)
    sim = {'use_sim_time': True}
    base_xy = [c for b in DEFAULT_BASES for c in b]
    over = parse_overrides(arg('swarm_params'))      # the same SwarmConfig values for every node

    actions = [
        ExecuteProcess(cmd=['gz', 'sim', '-r', paths['world']] + ([] if gui else ['-s', '--headless-rendering']),
                       output='log'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='log',
             parameters=[{'config_file': paths['bridge'], **sim}]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='log',
             parameters=[{'yaml_filename': paths['map'], 'topic_name': 'map', 'frame_id': 'map', **sim}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             output='log', parameters=[{'autostart': True, 'node_names': ['map_server'], **sim}]),
        Node(package='battery_swarm', executable='allocator_node', name='allocator', output='screen',
             parameters=[{'base_xy': base_xy, 'layout': 'warehouse',
                          'auto_gen_rate': float(arg('auto_gen_rate')), 'state_file': arg('state_file'),
                          **over, **sim}]),
        Node(package='battery_swarm', executable='dashboard_node', name='dashboard', output='screen',
             parameters=[{'port': int(arg('port')), 'sim_speed': 1.0, 'layout': 'warehouse',
                          'speed_locked': True, **sim}]),
    ]
    stacks = []
    for i, (sx, sy) in enumerate(start_poses(n), start=1):
        ns = f'robot_{i}'
        for pkg, exe in NAV2_NODES:
            stacks.append(Node(package=pkg, executable=exe, name=exe, namespace=ns, output='log',
                               parameters=[paths['nav2'][i - 1]]))
        stacks.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                           name='lifecycle_manager_navigation', namespace=ns, output='log',
                           parameters=[{'autostart': True, 'bond_timeout': 10.0,
                                        'node_names': [exe for _, exe in NAV2_NODES], **sim}]))
        stacks.append(Node(package='battery_swarm', executable='robot_node', name=ns, output='log',
                           parameters=[{'base_xy': base_xy, 'robot_id': i, 'start_x': sx, 'start_y': sy,
                                        'backend': 'nav2', **over, **sim}]))
    # Nav2 and robots once Gazebo is publishing the clock, odometry and scans.
    actions.append(TimerAction(period=float(arg('nav2_delay')), actions=stacks))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='6', description='robots in Gazebo (6 fits 16 GB)'),
        DeclareLaunchArgument('gui', default_value='true', description='show the Gazebo window'),
        DeclareLaunchArgument('port', default_value='8080', description='dashboard port'),
        DeclareLaunchArgument('auto_gen_rate', default_value='0.15',
                              description='tasks per simulated second (about 2/3 of a 6-robot fleet)'),
        DeclareLaunchArgument('nav2_delay', default_value='5.0', description='s to wait for Gazebo before Nav2'),
        DeclareLaunchArgument('swarm_params', default_value='',
                              description="SwarmConfig overrides, e.g. 'risk_method=1,bays_per_base=2'"),
        DeclareLaunchArgument('state_file', default_value='', description='allocator state file'),
        OpaqueFunction(function=_build),
    ])
