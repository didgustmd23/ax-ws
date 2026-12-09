"""D2 개발 live 연결 실행: d2_dev_live(원장 writer) + group_dev_publisher(같은 원장 읽기 전용, /ax/dev/ 출력).

인자: store_path(D2 원장, 필수), d1_store_dir(D1 로봇별 원장 폴더, 필수), live_file(기본 패키지
config/dev_live.json, 정차 자세는 미검증 가정값), robot_ids(쉼표 구분, 기본 robot_1~robot_4),
map_revision(기본 3), use_sim_time(기본 true: Gazebo·Nav2와 같이 띄움),
output_topic(기본 /ax/dev/d2_live/fleet_tasks), sqlite_wal(기본 true),
waiting_regions_file(선택, B3 구역 JSON), a3_goal_inputs_file(선택, 실제 A3 시험 요청 입력).
DEVELOPMENT_MIXED에서 A3 입력 파일을 지정하면 LOCAL_TASK를 live로 추가한다.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MIXED = 'DEVELOPMENT_MIXED'
LIVE_KINDS = ['ACTUATION', 'NAVIGATION']


# 인자 값을 읽어 두 노드를 만든다(robot_ids는 쉼표 문자열 → 목록)
def launch_nodes(context):
    value = {name: LaunchConfiguration(name).perform(context) for name in (
        'store_path', 'd1_store_dir', 'live_file', 'robot_ids', 'map_revision', 'use_sim_time',
        'output_topic', 'sqlite_wal', 'waiting_regions_file', 'a3_goal_inputs_file',
        'corridor_regions_file', 'corridor_policy_file', 'intake_file', 'intake_assignments_file',
        'arm_retraction_profiles_file', 'sim_placement_file', 'intake_trajectories_file',
        'require_intake_surface', 'require_intake_post_contact', 'transporter_first_at_destination')}
    sim = value['use_sim_time'].lower() == 'true'
    robots = [robot.strip() for robot in value['robot_ids'].split(',') if robot.strip()]
    live_kinds = LIVE_KINDS + (['LOCAL_TASK', 'HOLD', 'LOAD'] if value['a3_goal_inputs_file'] else [])
    if value['arm_retraction_profiles_file']:
        live_kinds += ['ARM_RETRACTED']
    if value['sim_placement_file']:
        live_kinds += ['PLACEMENT']

    live = Node(package='ax_fleet_manager', executable='d2_dev_live', name='d2_dev_live',
                output='screen',
                parameters=[{'mode': MIXED, 'live_kinds': live_kinds, 'robot_ids': robots,
                             'store_path': value['store_path'],
                             'd1_store_dir': value['d1_store_dir'],
                             'live_file': value['live_file'],
                             'sqlite_wal': value['sqlite_wal'].lower() == 'true',
                             'waiting_regions_file': value['waiting_regions_file'],
                             'corridor_regions_file': value['corridor_regions_file'],
                             'corridor_policy_file': value['corridor_policy_file'],
                             'fleet_tasks_topic': value['output_topic'],
                             'a3_goal_inputs_file': value['a3_goal_inputs_file'],
                             'arm_retraction_profiles_file': value['arm_retraction_profiles_file'],
                             'sim_placement_file': value['sim_placement_file'],
                             'intake_file': value['intake_file'],
                             'intake_assignments_file': value['intake_assignments_file'],
                             'intake_trajectories_file': value['intake_trajectories_file'],
                             'require_intake_surface': value['require_intake_surface'] == 'true',
                             'require_intake_post_contact': value['require_intake_post_contact'] == 'true',
                             'transporter_first_at_destination': value['transporter_first_at_destination'] == 'true',
                             'map_revision': int(value['map_revision']),
                             'use_sim_time': sim}])
    publisher = Node(package='ax_fleet_manager', executable='group_dev_publisher',
                     name='d2_group_dev_publisher', output='screen',
                     parameters=[{'mode': MIXED, 'live_kinds': live_kinds,
                                  'store_path': value['store_path'],
                                  'output_topic': value['output_topic'],
                                  'use_sim_time': sim}])

    return [live, publisher]


# 인자 선언 + 노드 생성
def generate_launch_description():
    share = Path(get_package_share_directory('ax_fleet_manager'))

    return LaunchDescription([
        DeclareLaunchArgument('store_path'),
        DeclareLaunchArgument('d1_store_dir'),
        DeclareLaunchArgument('sqlite_wal', default_value='true', choices=['false', 'true']),
        DeclareLaunchArgument('waiting_regions_file', default_value=''),
        DeclareLaunchArgument('corridor_regions_file', default_value=''),
        DeclareLaunchArgument('corridor_policy_file', default_value=''),
        DeclareLaunchArgument('a3_goal_inputs_file', default_value=''),
        DeclareLaunchArgument('arm_retraction_profiles_file', default_value=''),
        DeclareLaunchArgument('sim_placement_file', default_value=''),
        DeclareLaunchArgument('intake_file', default_value=''),
        DeclareLaunchArgument('intake_assignments_file', default_value=''),
        DeclareLaunchArgument('intake_trajectories_file', default_value=''),
        DeclareLaunchArgument('require_intake_surface', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('require_intake_post_contact', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('transporter_first_at_destination', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('live_file', default_value=str(share / 'config' / 'dev_live.json')),
        DeclareLaunchArgument('robot_ids', default_value='robot_1,robot_2,robot_3,robot_4'),
        DeclareLaunchArgument('map_revision', default_value='3'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('output_topic', default_value='/ax/dev/d2_live/fleet_tasks'),
        OpaqueFunction(function=launch_nodes),
    ])
