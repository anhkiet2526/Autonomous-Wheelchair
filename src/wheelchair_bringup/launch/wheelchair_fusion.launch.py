"""ROS 2 Humble. Reuse the existing hardware launch, with mapping disabled."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Run only one instance of the hardware driver and D435.
    hardware = GroupAction(
        condition=IfCondition(LaunchConfiguration('start_base')),
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('wheelchair_bringup'), 'launch',
                'wheelchair_real.launch.py'])),
            launch_arguments={'mapping': 'false'}.items(),
        )],
    )

    vo = Node(
        package='rtabmap_odom', executable='rgbd_odometry',
        name='test_rgbd_odometry', output='screen',
        parameters=[{
            'use_sim_time': False,
            'frame_id': 'base_footprint',
            'odom_frame_id': 'test_vo_odom',
            'publish_tf': False,
            'approx_sync': True,
            'qos': 2,
            'wait_for_transform': 0.3,
        }],
        remappings=[
            ('rgb/image', '/camera/camera/color/image_raw'),
            ('rgb/camera_info', '/camera/camera/color/camera_info'),
            ('depth/image', '/camera/camera/aligned_depth_to_color/image_raw'),
            ('odom', '/test/odom_visual'),
            ('odom_info', '/test/odom_info'),
        ],
    )

    # Order: x y z | roll pitch yaw | vx vy vz | wx wy wz | ax ay az
    # Both twists must refer to the robot base. Ignore absolute pose origins.
    def twist_mask(lateral):
        return [False, False, False, False, False, False,
                True, lateral, False, False, False, True,
                False, False, False]

    ekf = Node(
        condition=IfCondition(LaunchConfiguration('start_ekf')),
        package='robot_localization', executable='ekf_node',
        name='test_ekf', output='screen',
        parameters=[{
            'use_sim_time': False, 'frequency': 30.0,
            'sensor_timeout': 0.2, 'two_d_mode': True,
            'publish_tf': False, 'print_diagnostics': True,
            'world_frame': 'odom', 'odom_frame': 'odom',
            'base_link_frame': 'base_footprint',
            'odom0': '/odom', 'odom0_config': twist_mask(False),
            'odom0_queue_size': 20,
            'odom1': '/test/odom_visual', 'odom1_config': twist_mask(True),
            'odom1_queue_size': 10,
        }],
        remappings=[('odometry/filtered', '/test/odom_fused')],
    )
    return LaunchDescription([
        DeclareLaunchArgument('start_base', default_value='true',
                              description='Start wheelchair_real.launch.py once'),
        DeclareLaunchArgument('start_ekf', default_value='true'),
        hardware, vo, ekf,
    ])
