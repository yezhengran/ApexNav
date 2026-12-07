"""Physical target-search planner; sensors, perception and control run separately.

Requires measured intrinsics and an explicit localization topic. No Habitat
defaults, trajectory server, CAN driver or automatic exploration trigger.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    arguments = [DeclareLaunchArgument(name) for name in ('odom_topic', 'fx', 'fy', 'cx', 'cy')]
    arguments += [DeclareLaunchArgument('map_size_x', default_value='20.0'),
                  DeclareLaunchArgument('map_size_y', default_value='20.0'),
                  DeclareLaunchArgument('platform_parameters', default_value=
                      get_package_share_directory('exploration_manager')+'/config/tracer_mini.yaml')]
    parameters = {name + '_': LaunchConfiguration(name) for name in ('fx', 'fy', 'cx', 'cy', 'map_size_x', 'map_size_y')}
    parameters.update(is_real_world_='true', odometry_topic_=LaunchConfiguration('odom_topic'),
                      sensor_pose_topic_='/real_world/sensor_pose',
                      depth_topic_='/real_world/normalized_depth',
                      platform_parameters_=LaunchConfiguration('platform_parameters'))
    planner = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        get_package_share_directory('exploration_manager') + '/launch/algorithm_traj.launch.py'),
        launch_arguments=parameters.items())
    return LaunchDescription([*arguments, planner])
