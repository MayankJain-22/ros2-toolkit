import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_pkg = get_package_share_directory('tkbot_description')
    bringup_pkg = get_package_share_directory('tkbot_bringup')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    urdf_file = os.path.join(desc_pkg, 'urdf', 'tkbot.urdf.xacro')
    world_file = os.path.join(bringup_pkg, 'worlds', 'room.sdf')
    bridge_config = os.path.join(bringup_pkg, 'config', 'bridge.yaml')
    controllers_file = os.path.join(bringup_pkg, 'config', 'controllers.yaml')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file, ' controllers_file:=', controllers_file]),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'tkbot',
            '-topic', 'robot_description',
            '-z', '0.01',
        ],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-ros-args', '-r /diff_drive_controller/odom:=/odom',
        ],
        output='screen',
    )

    load_jsb_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    load_diff_drive_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_spawner],
        )
    )

    return LaunchDescription([
        gazebo,
        gz_bridge,
        robot_state_publisher,
        spawn_robot,
        load_jsb_after_spawn,
        load_diff_drive_after_jsb,
    ])
