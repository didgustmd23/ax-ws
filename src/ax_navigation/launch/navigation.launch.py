"""D1 only: consumes B2 map/TF; publishes TwistStamped exclusively to A4 input."""
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def parameters(robot, mobility, tree):
    if robot not in ('robot_1', 'robot_2', 'robot_3', 'robot_4'):
        raise ValueError('Unsupported robot_id')
    role = 'robot_1' if robot in ('robot_1', 'robot_3') else 'robot_2'
    footprint = str(mobility[role]['footprint_xy_m'])
    base, odom = robot + '/base_link', robot + '/odom'
    root = '/ax/' + robot
    def params(**values):
        return {'ros__parameters': {'use_sim_time': True, **values}}
    def costmap(global_map):
        cfg = dict(global_frame='map' if global_map else odom, robot_base_frame=base,
                   footprint=footprint, footprint_padding=0.0, resolution=.05,
                   update_frequency=5.0, publish_frequency=2.0,
                   transform_tolerance=.3, always_send_full_costmap=True,
                   plugins=(['static_layer'] if global_map else []) + ['obstacle_layer', 'inflation_layer'],
                   obstacle_layer={'plugin': 'nav2_costmap_2d::ObstacleLayer',
                       'observation_sources': 'front rear',
                       **{name: {'topic': root + '/sensors/' + name + '_lidar/scan_filtered',
                           'data_type': 'LaserScan', 'marking': True, 'clearing': True,
                           'expected_update_rate': .5,
                           'inf_is_valid': True, 'obstacle_max_range': 8.0,
                           'raytrace_max_range': 10.0, 'obstacle_min_range': .12,
                           'raytrace_min_range': .12, 'max_obstacle_height': 2.0}
                          for name in ('front', 'rear')}},
                   inflation_layer={'plugin': 'nav2_costmap_2d::InflationLayer',
                       'inflation_radius': 1.3, 'cost_scaling_factor': 3.0})
        if global_map:
            cfg.update(track_unknown_space=True, static_layer={
                'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/map',
                'map_subscribe_transient_local': True})
        else:
            cfg.update(rolling_window=True, width=6, height=6)
        return params(**cfg)
    follow_path = {'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                   'desired_linear_vel': .15, 'lookahead_dist': .35,
                   'rotate_to_heading_angular_vel': .2, 'max_angular_accel': .2,
                   'transform_tolerance': .3, 'use_collision_detection': True,
                   'max_allowed_time_to_collision_up_to_carrot': 2.0,
                   'regulated_linear_scaling_min_speed': .05, 'min_approach_linear_velocity': .05}
    grid_planner = {'plugin': 'nav2_navfn_planner::NavfnPlanner', 'tolerance': .1,
                    'allow_unknown': False}
    return {root: {
        'controller_server': params(controller_frequency=10.0, enable_stamped_cmd_vel=True,
            odom_topic=root + '/diff_drive_controller/odom',
            progress_checker_plugins=['progress_checker', 'wait_correction_progress'],
            goal_checker_plugins=['goal_checker', 'wait_goal_checker', 'wait_correction_goal_checker',
                                  'destination_goal_checker'],
            controller_plugins=['FollowPath', 'FollowWait'],
            progress_checker={'plugin': 'nav2_controller::PoseProgressChecker',
                'required_movement_radius': .1, 'required_movement_angle': .2,
                'movement_time_allowance': 10.0},
            wait_correction_progress={'plugin': 'nav2_controller::PoseProgressChecker',
                'required_movement_radius': .02, 'required_movement_angle': .06,
                'movement_time_allowance': 10.0},
            goal_checker={'plugin': 'nav2_controller::SimpleGoalChecker',
                'xy_goal_tolerance': .1, 'yaw_goal_tolerance': .1, 'stateful': True},
            wait_goal_checker={'plugin': 'nav2_controller::SimpleGoalChecker',
                'xy_goal_tolerance': .05, 'yaw_goal_tolerance': .02, 'stateful': True},
            wait_correction_goal_checker={'plugin': 'nav2_controller::SimpleGoalChecker',
                'xy_goal_tolerance': .055, 'yaw_goal_tolerance': .04, 'stateful': True},
            destination_goal_checker={'plugin': 'nav2_controller::SimpleGoalChecker',
                'xy_goal_tolerance': .025, 'yaw_goal_tolerance': .03, 'stateful': True},
            FollowPath=follow_path,
            FollowWait={**follow_path, 'rotate_to_heading_angular_vel': .1,
                        'min_approach_linear_velocity': .025}),
        'planner_server': params(planner_plugins=['GridBased', 'GridDijkstra'],
            GridBased={**grid_planner, 'use_astar': True},
            GridDijkstra={**grid_planner, 'use_astar': False}),
        'bt_navigator': params(global_frame='map', robot_base_frame=base,
            odom_topic=root + '/diff_drive_controller/odom', navigators=['navigate_to_pose'],
            navigate_to_pose={'plugin': 'nav2_bt_navigator::NavigateToPoseNavigator'},
            plugin_lib_names=['verify_waiting_pose'],
            # A busy controller can acknowledge a path update after Jazzy's 20 ms default.
            default_server_timeout=200,
            default_nav_to_pose_bt_xml=tree),
        'local_costmap': {'local_costmap': costmap(False)},
        'global_costmap': {'global_costmap': costmap(True)}}}


def setup(context):
    ids = LaunchConfiguration('robot_ids').perform(context).split(',')
    autostart = LaunchConfiguration('autostart').perform(context) == 'true'
    if not ids or len(ids) != len(set(ids)):
        raise ValueError('Unique robot_ids required')
    share = Path(get_package_share_directory('ax_navigation'))
    mobility = yaml.safe_load((Path(get_package_share_directory('ax_description')) /
                               'config/a1_validation.yaml').read_text())['mobility']
    runtime = tempfile.TemporaryDirectory(prefix='ax-nav2-')
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=lambda event, ctx: runtime.cleanup()))]
    for robot in ids:
        data = parameters(robot, mobility, str(share / 'config/navigate.xml'))
        path = Path(runtime.name) / (robot + '.yaml')
        path.write_text(yaml.safe_dump(data))
        namespace = '/ax/' + robot
        for package, executable in [('nav2_controller', 'controller_server'),
                                    ('nav2_planner', 'planner_server'),
                                    ('nav2_bt_navigator', 'bt_navigator')]:
            actions.append(Node(package=package, executable=executable, namespace=namespace,
                output='screen', parameters=[str(path)],
                remappings=[('tf', '/tf'), ('tf_static', '/tf_static'),
                            ('cmd_vel', 'nav/cmd_vel')]))
        actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', namespace=namespace, output='screen',
            parameters=[{'use_sim_time': True, 'autostart': autostart,
                'node_names': ['controller_server', 'planner_server', 'bt_navigator']}]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('robot_ids', default_value='robot_1,robot_2'),
                              DeclareLaunchArgument('autostart', default_value='false',
                                                    choices=['true', 'false']),
                              OpaqueFunction(function=setup)])
