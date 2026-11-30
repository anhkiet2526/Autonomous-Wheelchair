from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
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
        Command(['xacro ', model_file]), value_type=str,
    )
    visual_description = ParameterValue(
        Command(['xacro ', model_file, ' visual_only:=true']),
        value_type=str,
    )

    return LaunchDescription([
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
    ])
