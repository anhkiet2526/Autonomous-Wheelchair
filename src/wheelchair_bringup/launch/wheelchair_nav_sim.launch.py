from launch import LaunchDescription
from launch.actions import TimerAction
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from pathlib import Path

def generate_launch_description():
    description_share = FindPackageShare('wheelchair_description')
    bringup_share = FindPackageShare('wheelchair_bringup')
    rviz_config = str(
    Path.home() / 'Autonomous-Wheelchair' / 'src'
    / 'wheelchair_description' / 'rviz' / 'sim.rviz'
)



    model_file = PathJoinSubstitution([
        description_share, 'urdf', 'wheelchair_sim.urdf.xacro'
    ])

    controllers_file = PathJoinSubstitution([
        bringup_share, 'config', 'wheelchair_sim_controllers.yaml'
    ])

    robot_description = ParameterValue(
        Command(['xacro ', model_file]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            controllers_file,
        ],
        output='screen',
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )
    cmd_vel_relay = Node(
    package='topic_tools',
    executable='relay',
    arguments=[
        '/cmd_vel',
        '/diff_drive_controller/cmd_vel_unstamped',
    ],
    output='screen',
)
    rviz = Node(
    package='rviz2',
    executable='rviz2',
    arguments=['-d', rviz_config],
    output='screen',
    )
    

    return LaunchDescription([
    	robot_state_publisher,
    	control_node,
    	TimerAction(
        	period=3.0,
        	actions=[
                joint_state_spawner,
            	diff_drive_spawner,
        	]	,
    	),
    	cmd_vel_relay,
    	rviz,
	])
