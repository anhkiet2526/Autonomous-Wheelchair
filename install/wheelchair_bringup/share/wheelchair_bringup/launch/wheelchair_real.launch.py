from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare('wheelchair_description')

    model_file = PathJoinSubstitution([
        description_share, 'urdf', 'wheelchair_real.urdf.xacro',
    ])
    rviz_config = PathJoinSubstitution([
        description_share, 'rviz', 'wheelchair.rviz',
    ])

    hardware_description = ParameterValue(
        Command(['xacro ', model_file]),
        value_type=str,
    )
    visual_description = ParameterValue(
        Command(['xacro ', model_file, ' visual_only:=true']),
        value_type=str,
    )

    default_slam_config = str(
        Path.home() / 'Autonomous-Wheelchair' / 'slam_d435.yaml'
    )

    # Camera D435: chỉ bật depth, 424 x 240 ở 15 FPS.
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('realsense2_camera'),
                'launch',
                'rs_launch.py',
            ])
        ),
        launch_arguments={
            'enable_depth': 'true',
            'enable_color': 'false',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'depth_module.depth_profile': '424x240x15',
            'publish_tf': 'true',
        }.items(),
    )

    # Chuyển ảnh depth thành LaserScan trên /scan.
    depth_to_scan = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        output='screen',
        remappings=[
            ('depth', '/camera/camera/depth/image_rect_raw'),
            ('depth_camera_info', '/camera/camera/depth/camera_info'),
            ('scan', '/scan'),
        ],
        parameters=[{
            'output_frame': 'camera_depth_frame',
            'scan_height': 100,
            'scan_time': 0.0667,
            'range_min': 0.3,
            'range_max': 5.0,
        }],
    )

    # SLAM trên xe thật, dùng đúng file cấu hình của dự án.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('slam_toolbox'),
                'launch',
                'online_async_launch.py',
            ])
        ),
        launch_arguments={
            'slam_params_file': LaunchConfiguration('slam_config'),
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('mapping', default_value='true'),
        DeclareLaunchArgument('slam_config', default_value=default_slam_config),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': visual_description}],
            output='screen',
        ),

        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[{
                'robot_description': hardware_description,
                'update_rate': 50,
            }],
            output='screen',
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),

        Node(
            package='wheelchair_path_tools',
            executable='odom_to_path',
            output='screen',
        ),

        GroupAction(
            condition=IfCondition(LaunchConfiguration('mapping')),
            actions=[
                GroupAction(actions=[camera]),
                depth_to_scan,
                slam,
            ],
        ),
    ])
