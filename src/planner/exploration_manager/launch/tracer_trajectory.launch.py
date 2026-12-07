"""Bounded physical trajectory output only; no CAN driver or automatic trigger.

Requires continuous world/base_link odometry. Stops are latched until restart.
The separate hardware driver still needs command/feedback timeouts and arming.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_topic', default_value='/localization/odom'),
        DeclareLaunchArgument('command_topic', default_value='/tracer/requested_velocity'),
        Node(package='trajectory_manager', executable='traj_server', output='screen',
            parameters=[get_package_share_directory('trajectory_manager')+'/config/control_param.yaml',
                {'physical_mode': True, 'need_init': False, 'odom_timeout_s': .25,
                 'rotation_timeout_s': 30., 'max_correction_vel': .03, 'max_correction_omega': .1}],
            remappings=[('odometry', LaunchConfiguration('odom_topic')),
                        ('trajectory', '/planning/trajectory'),
                        ('cmd_vel', LaunchConfiguration('command_topic'))])
    ])
