"""
Physical RGB-D adapter to the shared Q8-C2 action/review FSM.
No simulator, sensors, motor driver, trajectory server or automatic trigger.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os
import math


def generate_launch_description():
    # Get package directories
    exploration_manager_share = get_package_share_directory('exploration_manager')
    trajectory_manager_share = get_package_share_directory('trajectory_manager')
    lkh_mtsp_solver_share = get_package_share_directory('lkh_mtsp_solver')


    # Declare launch arguments
    map_size_x_arg = DeclareLaunchArgument('map_size_x_', default_value='20.0')
    map_size_y_arg = DeclareLaunchArgument('map_size_y_', default_value='20.0')
    odometry_topic_arg = DeclareLaunchArgument('odometry_topic_', default_value='/localization/odom')
    sensor_pose_topic_arg = DeclareLaunchArgument('sensor_pose_topic_', default_value='/real_world/sensor_pose')
    depth_topic_arg = DeclareLaunchArgument('depth_topic_', default_value='/real_world/normalized_depth')
    occupancy_source_arg = DeclareLaunchArgument('occupancy_source', default_value='laser_front150',
        choices=['laser_front150', 'rgbd', 'depth'])
    inflation_arg = DeclareLaunchArgument('planning_inflation', default_value='0.35')
    clearing_arg = DeclareLaunchArgument('dynamic_depth', default_value='false', choices=['true','false'])
    ground_arg = DeclareLaunchArgument('ground_free', default_value='false', choices=['true','false'])
    height_arg = DeclareLaunchArgument('height_policy', default_value='legacy',
                                       choices=['legacy','floor20','observed20','binary20'])
    measured_arg = DeclareLaunchArgument('measured_approach', default_value='false', choices=['true','false'])
    async_arg = DeclareLaunchArgument('async_mapping', default_value='false', choices=['true','false'])
    range_arg = DeclareLaunchArgument('horizontal_range_m', default_value='0.0')
    target_range_arg = DeclareLaunchArgument('independent_target_range', default_value='false', choices=['true','false'])
    flat_room_arg = DeclareLaunchArgument('flat_room', default_value='false', choices=['true','false'])
    residual_arg = DeclareLaunchArgument('isolated_residuals', default_value='false', choices=['true','false'])
    visit_keys = ['visited_radius_m', *('base_in_optical_'+axis for axis in 'xyz')]
    visit_args = [DeclareLaunchArgument(key, default_value='0.0') for key in visit_keys]
    soft_arg = DeclareLaunchArgument('soft_inflation', default_value='false', choices=['true','false'])
    strict_arg = DeclareLaunchArgument('strict_inflation', default_value='false', choices=['true','false'])
    candidate_arg = DeclareLaunchArgument('candidate_frontiers', default_value='false', choices=['true','false'])
    approach_view_arg = DeclareLaunchArgument('frontier_approach', default_value='false', choices=['true','false'])
    pivot_arg = DeclareLaunchArgument('unknown_pivot', default_value='false', choices=['true','false'])
    reroute_arg = DeclareLaunchArgument('turn_replan', default_value='false', choices=['true','false'])
    blind_arg = DeclareLaunchArgument('blind_zone_free', default_value='false', choices=['true','false'])
    compact_arg = DeclareLaunchArgument('compact_body', default_value='false', choices=['true','false'])
    body_arg = DeclareLaunchArgument('body_planning', default_value='false', choices=['true','false'])
    retreat_arg = DeclareLaunchArgument('supervised_retreat', default_value='false', choices=['true','false'])
    progress_arg = DeclareLaunchArgument('frontier_progress_s', default_value='0.0')
    directional_arg = DeclareLaunchArgument('directional_replan', default_value='false', choices=['true','false'])
    continuous_arg = DeclareLaunchArgument('continuous', default_value='false', choices=['true','false'])
    odom_age_arg = DeclareLaunchArgument('odom_max_age_ms', default_value='250', choices=['250','400'])
    visual_recovery_arg = DeclareLaunchArgument('visual_recovery', default_value='false', choices=['true','false'])
    stable_arg = DeclareLaunchArgument('stabilize_approach', default_value='false', choices=['true','false'])
    confirmed_arg = DeclareLaunchArgument('prefer_confirmed_target', default_value='true', choices=['true','false'])
    cx_arg = DeclareLaunchArgument('cx_')
    cy_arg = DeclareLaunchArgument('cy_')
    fx_arg = DeclareLaunchArgument('fx_')
    fy_arg = DeclareLaunchArgument('fy_')

    # Load trajectory planning parameters
    planning_param_file = os.path.join(
        trajectory_manager_share, 'config', 'planning_param.yaml'
    )

    # Calculate perception angles
    left_angle = 30 * math.pi / 180.0
    right_angle = 30 * math.pi / 180.0

    # Main exploration node
    exploration_node = Node(
        package='exploration_manager',
        executable='exploration_node',
        name='exploration_node',
        output='screen',
        parameters=[
            planning_param_file,
            {
                # FSM mode selection
                'is_real_world': True,
                'navigation.shared_review': True,
                'navigation.step_sync': True,
                'navigation.continuous': ParameterValue(LaunchConfiguration('continuous'), value_type=bool),
                'navigation.odom_max_age_ms': ParameterValue(LaunchConfiguration('odom_max_age_ms'), value_type=int),
                'navigation.visual_recovery': ParameterValue(LaunchConfiguration('visual_recovery'), value_type=bool),
                'navigation.stabilize_approach': ParameterValue(LaunchConfiguration('stabilize_approach'), value_type=bool),
                'navigation.prefer_confirmed_target': ParameterValue(LaunchConfiguration('prefer_confirmed_target'), value_type=bool),
                'review.enabled': True,
                'review.automatic': True,
                'review.fused': True,
                'review.confidence': True,
                'review.annular': True,
                'review.choice_no_frontier': True,
                'review.choice': True,
                'review.late_step': 400,
                'review.lineage': True,
                'review.stop_check': False,
                'review.preserve_stop': False,

                # Mapping - SDF Map (C++ uses dots)
                'sdf_map.ray_mode': 0,
                'sdf_map.resolution': 0.05,
                'sdf_map.map_size_x': LaunchConfiguration('map_size_x_'),
                'sdf_map.map_size_y': LaunchConfiguration('map_size_y_'),
                'sdf_map.obstacles_inflation': 0.18,
                'sdf_map.local_bound': 5.0,
                'sdf_map.p_hit': 0.90,
                'sdf_map.p_miss': 0.48,
                'sdf_map.p_min': 0.10,
                'sdf_map.p_max': 0.98,
                'sdf_map.p_occ': 0.80,
                'sdf_map.max_ray_length': 4.99,
                'sdf_map.optimistic': False,
                'sdf_map.signed_dist': False,

                # Map ROS
                'map_ros/occupancy_source': LaunchConfiguration('occupancy_source'),
                'map_ros/dynamic_depth': ParameterValue(LaunchConfiguration('dynamic_depth'), value_type=bool),
                'map_ros/ground_free': ParameterValue(LaunchConfiguration('ground_free'), value_type=bool),
                'map_ros/height_policy': LaunchConfiguration('height_policy'),
                'map_ros/isolated_residuals': ParameterValue(LaunchConfiguration('isolated_residuals'), value_type=bool),
                **{'map_ros/'+key: ParameterValue(LaunchConfiguration(key), value_type=float)
                   for key in visit_keys},
                'map_ros/async_mapping': ParameterValue(LaunchConfiguration('async_mapping'), value_type=bool),
                'map_ros/horizontal_range_m': ParameterValue(LaunchConfiguration('horizontal_range_m'), value_type=float),
                'map_ros/independent_target_range': ParameterValue(LaunchConfiguration('independent_target_range'), value_type=bool),
                'map_ros/flat_room': ParameterValue(LaunchConfiguration('flat_room'), value_type=bool),
                'navigation.measured_approach': ParameterValue(LaunchConfiguration('measured_approach'), value_type=bool),
                'navigation.soft_inflation': ParameterValue(LaunchConfiguration('soft_inflation'), value_type=bool),
                'navigation.strict_inflation': ParameterValue(LaunchConfiguration('strict_inflation'), value_type=bool),
                'navigation.candidate_frontiers': ParameterValue(LaunchConfiguration('candidate_frontiers'), value_type=bool),
                'navigation.frontier_approach': ParameterValue(LaunchConfiguration('frontier_approach'), value_type=bool),
                'navigation.unknown_pivot': ParameterValue(LaunchConfiguration('unknown_pivot'), value_type=bool),
                'map_ros/blind_zone_free': ParameterValue(LaunchConfiguration('blind_zone_free'), value_type=bool),
                'navigation.compact_body': ParameterValue(LaunchConfiguration('compact_body'), value_type=bool),
                'navigation.body_planning': ParameterValue(LaunchConfiguration('body_planning'), value_type=bool),
                'navigation.supervised_retreat': ParameterValue(LaunchConfiguration('supervised_retreat'), value_type=bool),
                'navigation.frontier_progress_s': ParameterValue(LaunchConfiguration('frontier_progress_s'), value_type=float),
                'navigation.turn_replan': ParameterValue(LaunchConfiguration('turn_replan'), value_type=bool),
                'navigation.directional_replan': ParameterValue(LaunchConfiguration('directional_replan'), value_type=bool),
                'map_ros/publish_occupancy_grid': True,
                'map_ros/cx': LaunchConfiguration('cx_'),
                'map_ros/cy': LaunchConfiguration('cy_'),
                'map_ros/fx': LaunchConfiguration('fx_'),
                'map_ros/fy': LaunchConfiguration('fy_'),
                'map_ros/depth_filter_maxdist': 4.99,
                'map_ros/depth_filter_mindist': 0.0,
                'map_ros/depth_filter_margin': 2,
                'map_ros/filter_min_height': 0.28,
                'map_ros/filter_max_height': 1.18,
                'map_ros/k_depth_scaling_factor': 65535.0,
                'map_ros/skip_pixel': 1,
                'map_ros/frame_id': 'world',
                'map_ros/virtual_ground_height': -0.34,

                # Exploration manager
                'exploration/policy': 2,  # 0: distance 1: semantic 2: hybrid 3: TSP
                'exploration/sigma_threshold': 0.015,
                'exploration/max_to_mean_threshold': 1.10,
                'exploration/max_to_mean_percentage': 0.90,
                'exploration/tsp_dir': os.path.join(lkh_mtsp_solver_share, 'resource'),

                # Frontier (C++ uses dots)
                'frontier.cluster_min': 2,
                'frontier.cluster_size_xy': 0.65,
                'frontier.min_view_finish_fraction': 0.2,
                'frontier.min_contain_unknown': 30,

                # Object (C++ uses dots)
                'object.min_observation_num': 2,
                'object.fusion_type': 1,  # 0: no_fusion 1: ours 2: max
                'object.use_observation': True,
                'object.vis_cloud': True,

                # Perception utils (C++ uses dots)
                'perception_utils.left_angle': left_angle,
                'perception_utils.right_angle': right_angle,
                'perception_utils.max_dist': 4.0,
                'perception_utils.vis_dist': 1.0,

                # A* path searching (C++ uses dots)
                'astar.lambda_heu': 1.0,
                'astar.resolution_astar': 0.1,
            },
            os.path.join(exploration_manager_share, 'config', 'tracer_mini.yaml'),
            {'sdf_map.obstacles_inflation': ParameterValue(LaunchConfiguration('planning_inflation'),value_type=float)},
        ],
        remappings=[
            ('/habitat/apply_observation', '/real_world/objectnav/apply_observation'),
            ('/habitat/review_evidence', '/real_world/objectnav/review_evidence'),
            ('/habitat/state', '/real_world/objectnav/state'),
            ('/habitat/inspection_ack', '/real_world/objectnav/inspection_ack'),
            ('/habitat/inspection_request', '/real_world/objectnav/inspection_request'),
            ('/habitat/review_target', '/real_world/objectnav/review_target'),
            ('/habitat/review_ack', '/real_world/objectnav/review_ack'),
            ('/habitat/review_result', '/real_world/objectnav/review_result'),
            ('/habitat/scored_review_result', '/real_world/objectnav/scored_review_result'),
            ('/habitat/comparison_request', '/real_world/objectnav/comparison_request'),
            ('/habitat/comparison_result', '/real_world/objectnav/comparison_result'),
            ('/habitat/comparison_ack', '/real_world/objectnav/comparison_ack'),
            ('/habitat/plan_action', '/real_world/objectnav/plan_action'),

            ('/odom_world', LaunchConfiguration('odometry_topic_')),
            ('/map_ros/pose', LaunchConfiguration('sensor_pose_topic_')),
            ('/map_ros/depth', LaunchConfiguration('depth_topic_')),
        ]
    )

    # TSP solver node
    tsp_solver_node = Node(
        package='lkh_mtsp_solver',
        executable='tsp_node',
        name='tsp_solver',
        output='log',
        parameters=[{
            'exploration/tsp_dir': os.path.join(lkh_mtsp_solver_share, 'resource'),
        }]
    )

    return LaunchDescription([
        # Arguments
        continuous_arg,
        odom_age_arg,
        visual_recovery_arg,
        stable_arg,
        confirmed_arg,
        inflation_arg,
        clearing_arg,
        ground_arg,
        height_arg,
        measured_arg,
        reroute_arg,
        directional_arg,
        blind_arg,
        compact_arg,
        body_arg,
        retreat_arg,
        progress_arg,
        soft_arg,
        strict_arg,
        candidate_arg,
        approach_view_arg,
        pivot_arg,
        async_arg,
        range_arg,
        target_range_arg,
        flat_room_arg,
        *visit_args,
        residual_arg,
        map_size_x_arg,
        map_size_y_arg,
        odometry_topic_arg,
        sensor_pose_topic_arg,
        depth_topic_arg,
        occupancy_source_arg,
        cx_arg,
        cy_arg,
        fx_arg,
        fy_arg,
        # Nodes
        exploration_node,
        tsp_solver_node,
    ])
