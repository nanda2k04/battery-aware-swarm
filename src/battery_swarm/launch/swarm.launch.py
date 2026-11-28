from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from battery_swarm.core.config import DEFAULT_BASES, SwarmConfig
from battery_swarm.core.layout import make_layout


def _build(context, *_):
    n = int(LaunchConfiguration('robots').perform(context))
    port = int(LaunchConfiguration('port').perform(context))
    auto = LaunchConfiguration('auto_gen').perform(context).lower() == 'true'
    rate = float(LaunchConfiguration('auto_gen_rate').perform(context))
    speed = float(LaunchConfiguration('sim_speed').perform(context))
    plan = LaunchConfiguration('layout').perform(context).lower()
    if plan not in ('warehouse', 'open'):
        raise ValueError(f"layout must be 'warehouse' or 'open', not {plan!r}")
    wh = 1.0 if plan == 'warehouse' else 0.0
    base_xy = [c for b in DEFAULT_BASES for c in b]
    common = {'base_xy': base_xy, 'warehouse_layout': wh}
    layout = make_layout(SwarmConfig(warehouse_layout=wh), DEFAULT_BASES)

    nodes = [
        Node(package='battery_swarm', executable='allocator_node', name='allocator',
             output='screen',
             parameters=[common, {'auto_gen': auto, 'auto_gen_rate': rate}]),
        Node(package='battery_swarm', executable='dashboard_node', name='dashboard',
             output='screen', parameters=[{'port': port, 'sim_speed': speed}]),
    ]
    # Each robot starts parked in a charging bay (warehouse: alternating between the stations).
    for i in range(n):
        bx, by = layout.start_bay(i)
        nodes.append(Node(
            package='battery_swarm', executable='robot_node', name=f'robot_{i + 1}',
            output='log',
            parameters=[common, {'robot_id': i + 1, 'start_x': bx, 'start_y': by}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='18'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('auto_gen', default_value='true'),
        DeclareLaunchArgument('auto_gen_rate', default_value='0.65'),
        DeclareLaunchArgument('sim_speed', default_value='3.0'),
        DeclareLaunchArgument('layout', default_value='warehouse'),     # or 'open' (the original floor)
        OpaqueFunction(function=_build),
    ])
