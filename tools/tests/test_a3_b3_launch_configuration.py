"""ROS 노드를 만들지 않고 A3·B3 실행 설정의 사전 거절을 검사합니다."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
# domain 예약은 ROS 노드를 만드는 파일에만 둔다. 설정 오류 검사는 항상 실행한다.

class LaunchConfigurationTests(unittest.TestCase):
    """Reject robot/model mistakes before a partially configured pair starts."""

    def test_invalid_pairing_and_revision_rejected(self):
        # [핵심] 로봇 ID 중복·모델 개수 불일치·잘못된 지도 버전은 노드 시작 전에 걸러야 합니다.
        from launch import LaunchContext

        spec = importlib.util.spec_from_file_location(
            'kim_handoff_launch', ROOT / 'src/ax_task_executor/launch/team_handoff.launch.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        cases = [dict(robot_ids='robot_1,robot_1'), dict(robot_models='AX_1'),
                 dict(robot_models='AX_1,UNKNOWN'), dict(robot_ids='robot_1,robot_9'),
                 dict(map_revision='0'), dict(map_revision='not-an-integer')]
        for case in cases:
            with self.subTest(case=case):
                context = LaunchContext()
                context.launch_configurations.update(
                    robot_ids='robot_1,robot_2', robot_models='AX_1,AX_2',
                    regions_file='', map_revision='1')
                context.launch_configurations.update(case)
                with self.assertRaises(ValueError):
                    module.setup_nodes(context)
