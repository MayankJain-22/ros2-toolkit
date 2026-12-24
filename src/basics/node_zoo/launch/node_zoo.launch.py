"""Launch file for the node_zoo package."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Generate launch description loading node_zoo.yaml with rate override."""
    rate_arg = DeclareLaunchArgument(
        'rate',
        default_value='2.0',
        description='Temperature sensor publish rate in Hz',
    )

    # PathJoinSubstitution resolves share/node_zoo/config/node_zoo.yaml after install.
    params_file = PathJoinSubstitution([
        FindPackageShare('node_zoo'),
        'config',
        'node_zoo.yaml',
    ])

    sensor_node = Node(
        package='node_zoo',
        executable='sensor_sim',
        namespace='p1',
        # node name must match YAML key
        name='sensor_sim',
        parameters=[
            params_file,
            {'publish_rate_hz': LaunchConfiguration('rate')},
        ],
        remappings=[('temperature', 'sensors/temperature')],
        output='screen',
    )

    monitor_node = Node(
        package='node_zoo',
        executable='monitor',
        namespace='p1',
        # node name must match YAML key
        name='monitor',
        parameters=[params_file],
        remappings=[('temperature', 'sensors/temperature')],
        output='screen',
    )

    countdown_node = Node(
        package='node_zoo',
        executable='countdown_server',
        namespace='p1',
        # node name must match YAML key
        name='countdown_server',
        output='screen',
    )

    return LaunchDescription([
        rate_arg,
        sensor_node,
        monitor_node,
        countdown_node,
    ])
