from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from battery_swarm.core.layout import Warehouse
from battery_swarm.ros_params import parse_overrides


def _build(context, *_):
    n = int(LaunchConfiguration('robots').perform(context))
    port = int(LaunchConfiguration('port').perform(context))
    auto = LaunchConfiguration('auto_gen').perform(context).lower() == 'true'
    rate = float(LaunchConfiguration('auto_gen_rate').perform(context))
    speed = float(LaunchConfiguration('sim_speed').perform(context))
    floor = Warehouse()
    # swarm_params:='risk_method=1,drain_spike_prob=0.05': the same SwarmConfig values for every node
    over = parse_overrides(LaunchConfiguration('swarm_params').perform(context))

    nodes = [
        Node(package='battery_swarm', executable='allocator_node', name='allocator',
             output='screen',
             parameters=[{'auto_gen': auto, 'auto_gen_rate': rate,
                          'state_file': LaunchConfiguration('state_file').perform(context), **over}]),
        Node(package='battery_swarm', executable='dashboard_node', name='dashboard',
             output='screen', parameters=[{'port': port, 'sim_speed': speed, **over}]),
    ]
    # Each robot starts parked in a charging bay (alternating between the charger rows).
    for i in range(n):
        bx, by = floor.start_bay(i)
        nodes.append(Node(
            package='battery_swarm', executable='robot_node', name=f'robot_{i + 1}',
            output='log',
            parameters=[{'robot_id': i + 1, 'start_x': bx, 'start_y': by, **over}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='18'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('auto_gen', default_value='true'),
        DeclareLaunchArgument('auto_gen_rate', default_value='0.65'),
        DeclareLaunchArgument('sim_speed', default_value='3.0'),
        DeclareLaunchArgument('swarm_params', default_value='',
                              description="SwarmConfig overrides, e.g. 'risk_method=1,drain_spike_prob=0.05'"),
        DeclareLaunchArgument('state_file', default_value='',
                              description='allocator state file (tasks, learned drains) to survive restarts'),
        OpaqueFunction(function=_build),
    ])
