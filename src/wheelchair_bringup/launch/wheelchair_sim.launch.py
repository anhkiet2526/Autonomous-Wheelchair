from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    home = Path.home()
    bringup_share = FindPackageShare('wheelchair_bringup')
    nav2_share = FindPackageShare('nav2_bringup')

    map_yaml = str(
        home / 'Autonomous-Wheelchair' / 'maps' / 'map_site_c.yaml'
    )
    nav2_params = str(
        home / 'Autonomous-Wheelchair' / 'config' / 'nav2_params.yaml'
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                bringup_share, 'launch', 'wheelchair_sim.launch.py'
            ])
        )
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_yaml,
            'use_sim_time': False,
        }],
    )

    map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    # Odom mô phỏng bắt đầu ở (0, 0), đặt robot vào điểm bạn đã chọn trên map.
    map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_sim',
        arguments=[
            '--x', '13.866244',
            '--y', '-4.063189',
            '--z', '0',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '0',
            '--frame-id', 'map',
            '--child-frame-id', 'odom',
        ],
        output='screen',
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                nav2_share, 'launch', 'navigation_launch.py'
            ])
        ),
        launch_arguments={
            'use_sim_time': 'False',
            'autostart': 'True',
            'params_file': nav2_params,
        }.items(),
    )

    cmd_vel_relay = Node(
        package='topic_tools',
        executable='relay',
        name='cmd_vel_to_sim_controller',
        arguments=[
            '/cmd_vel',
            '/diff_drive_controller/cmd_vel_unstamped',
        ],
        output='screen',
    )



    return LaunchDescription([
        simulation,
        map_server,
        map_lifecycle,
        map_to_odom,
        navigation,
        cmd_vel_relay,
    ])
