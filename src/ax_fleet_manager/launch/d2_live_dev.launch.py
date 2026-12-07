"""D2 개발 live 연결 실행: d2_dev_live(원장 writer) + group_dev_publisher(같은 원장 읽기 전용, /ax/dev/ 출력).

인자: store_path(D2 원장, 필수), d1_store_dir(D1 로봇별 원장 폴더, 필수), live_file(기본 패키지
config/dev_live.json, 정차 자세는 미검증 가정값), robot_ids(쉼표 구분, 기본 robot_1~robot_4),
map_revision(기본 2), use_sim_time(기본 true: Gazebo·Nav2와 같이 띄움),
output_topic(기본 /ax/dev/d2_live/fleet_tasks).
모드는 DEVELOPMENT_MIXED, live_kinds는 ACTUATION·NAVIGATION 고정이다(노드가 그 밖을 시작 거부).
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
        'output_topic')}
    sim = value['use_sim_time'].lower() == 'true'
    robots = [robot.strip() for robot in value['robot_ids'].split(',') if robot.strip()]

    live = Node(package='ax_fleet_manager', executable='d2_dev_live', name='d2_dev_live',
                output='screen',
                parameters=[{'mode': MIXED, 'live_kinds': LIVE_KINDS, 'robot_ids': robots,
                             'store_path': value['store_path'],
                             'd1_store_dir': value['d1_store_dir'],
                             'live_file': value['live_file'],
                             'map_revision': int(value['map_revision']),
                             'use_sim_time': sim}])
    publisher = Node(package='ax_fleet_manager', executable='group_dev_publisher',
                     name='d2_group_dev_publisher', output='screen',
                     parameters=[{'mode': MIXED, 'live_kinds': LIVE_KINDS,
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
        DeclareLaunchArgument('live_file', default_value=str(share / 'config' / 'dev_live.json')),
        DeclareLaunchArgument('robot_ids', default_value='robot_1,robot_2,robot_3,robot_4'),
        DeclareLaunchArgument('map_revision', default_value='2'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('output_topic', default_value='/ax/dev/d2_live/fleet_tasks'),
        OpaqueFunction(function=launch_nodes),
    ])
