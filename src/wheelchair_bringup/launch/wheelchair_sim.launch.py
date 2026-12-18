from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    database_dir = Path.home() / '.ros'
    database_dir.mkdir(parents=True, exist_ok=True)

    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    default_database_path = str(database_dir / f'map_khu_vuc_{timestamp}.db')

    real_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('wheelchair_bringup'),
                'launch',
                'wheelchair_real.launch.py',
            ])
        ),
        launch_arguments={
            'mapping': 'true',
            'database_path': LaunchConfiguration('database_path'),
            'scan_height': LaunchConfiguration('scan_height'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'database_path',
            default_value=default_database_path,
        ),
        DeclareLaunchArgument('scan_height', default_value='20'),
        real_launch,
    ])
