"""Minimal ROS 2 launch file template with namespace, params, remap, and launch arg."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Build LaunchDescription with a configurable parameter argument."""
    param_arg = DeclareLaunchArgument(
        'param_value',
        default_value='1.0',
        description='Override parameter passed to the target node',
    )

    # PathJoinSubstitution resolves share paths at launch time after package installation.
    params_file = PathJoinSubstitution([
        FindPackageShare('your_package'),
        'config',
        'params.yaml',
    ])

    target_node = Node(
        package='your_package',
        executable='target_executable',
        namespace='ns1',
        # node name must match YAML key
        name='target_node',
        parameters=[
            params_file,
            {'example_param': LaunchConfiguration('param_value')},
        ],
        remappings=[('input_topic', 'remapped_topic')],
        output='screen',
    )

    return LaunchDescription([
        param_arg,
        target_node,
    ])
