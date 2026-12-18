from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare('wheelchair_description')

    model_file = PathJoinSubstitution([
        description_share,
        'urdf',
        'wheelchair_real.urdf.xacro',
    ])

    hardware_description = ParameterValue(
        Command(['xacro ', model_file]),
        value_type=str,
    )

    visual_description = ParameterValue(
        Command(['xacro ', model_file, ' visual_only:=true']),
        value_type=str,
    )

    default_database_path = str(
        Path.home() / '.ros' / 'wheelchair_rtabmap_scan.db'
    )

    rviz_config = str(
        Path.home()
        / 'Autonomous-Wheelchair'
        / 'src'
        / 'wheelchair_description'
        / 'rviz'
        / 'wheelchair.rviz'
    )

    # D435: RGB + depth, đồng bộ ở 424x240 @ 30 Hz.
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
            'enable_color': 'true',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'pointcloud.enable': 'true',
            'depth_module.depth_profile': '640x480x30',
            'rgb_camera.color_profile': '640x480x30',
            'enable_sync': 'true',
            'align_depth.enable': 'true',
            'publish_tf': 'true',
        }.items(),
    )

    # Tạo LaserScan 2D từ depth thô của D435.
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
            'scan_height': 150,
            'scan_time': 0.0333,
            'range_min': 0.25,
            'range_max': 3.5,
        }],
    )

    # RTAB-Map nhận /scan để tạo occupancy grid 2D;
    # RGB-D vẫn được đồng bộ để nhận dạng và loop closure.
    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rtabmap_launch'),
                'launch',
                'rtabmap.launch.py',
            ])
        ),
        launch_arguments={
            'use_sim_time': 'false',

            'frame_id': 'base_footprint',
            'odom_topic': '/odom',
            'visual_odometry': 'false',

            'rgb_topic': '/camera/camera/color/image_raw',
            'depth_topic': (
                '/camera/camera/aligned_depth_to_color/image_raw'
            ),
            'camera_info_topic': (
                '/camera/camera/color/camera_info'
            ),

            'rgbd_sync': 'true',
            'approx_sync': 'true',
            'approx_rgbd_sync': 'true',

            'subscribe_scan': 'true',
            'scan_topic': '/scan',

            # Tắt RViz/GUI mặc định của RTAB-Map.
            'rtabmap_viz': 'false',
            'rviz': 'false',

            'database_path': LaunchConfiguration('database_path'),

           
	    'args': (
                '--Rtabmap/DetectionRate 2 '
                '--Rtabmap/LoopThr 0.11 '
                '--RGBD/NeighborLinkRefining true '
                '--Mem/IncrementalMemory true '
                '--RGBD/CreateOccupancyGrid true '
                '--Reg/Strategy 0 '
                '--Grid/Sensor 0 '
                '--Grid/FromDepth false '
                '--Grid/RayTracing true '
                '--Grid/3D false '
                '--Grid/NoiseFilteringRadius 0.10 '
                '--Grid/MinClusterSize 2'
            ),
            
        }.items(),
    )

    # Mở RViz theo cấu hình đã lưu.
    rviz_2d = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mapping',
            default_value='true',
        ),
        DeclareLaunchArgument(
            'database_path',
            default_value=default_database_path,
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': visual_description,
            }],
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
            package='wheelchair_path_tools',
            executable='odom_to_path',
            output='screen',
        ),

        depth_to_scan,
        rviz_2d,
        camera,
        
        GroupAction(
            condition=IfCondition(LaunchConfiguration('mapping')),
            actions=[
                rtabmap,
            ],
        ),
    ])
