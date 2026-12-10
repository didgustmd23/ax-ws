"""D3 노드에 시계·영역·정책·원장 설정을 전달합니다."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """시뮬레이션 시계 기본값과 선택 설정을 포함한 실행 구성을 만듭니다."""
    return LaunchDescription(
        [
            # Gazebo 입력 시각과 비교 시계를 맞춥니다. 실제 시계 환경에서는 false를 명시합니다.
            # 이 launch 실행이나 영역 승인은 허가 정책 합의를 뜻하지 않습니다.
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('regions_file', default_value=''),
            DeclareLaunchArgument('grant_policy_file', default_value=''),
            DeclareLaunchArgument('fleet_tasks_topic', default_value='/ax/fleet/tasks'),
            DeclareLaunchArgument('robot_ids', default_value='[robot_1, robot_2]'),
            DeclareLaunchArgument('database', default_value=''),
            Node(
                package='ax_corridor_manager',
                executable='corridor_manager',
                parameters=[
                    {
                        'use_sim_time': ParameterValue(
                            LaunchConfiguration('use_sim_time'), value_type=bool
                        ),
                        'regions_file': ParameterValue(
                            LaunchConfiguration('regions_file'), value_type=str
                        ),
                        'grant_policy_file': ParameterValue(
                            LaunchConfiguration('grant_policy_file'), value_type=str
                        ),
                        'fleet_tasks_topic': ParameterValue(
                            LaunchConfiguration('fleet_tasks_topic'), value_type=str
                        ),
                        'robot_ids': LaunchConfiguration('robot_ids'),
                        'database': ParameterValue(
                            LaunchConfiguration('database'), value_type=str
                        ),
                    }
                ],
                output='screen',
            ),
        ]
    )
