"""A3 시험 domain에서 실제 C2 형식 메시지→C3 후보 DDS 연결을 확인합니다."""

from pathlib import Path
import sys
import tempfile
import time
import unittest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock

ROOT = Path(__file__).resolve().parents[2]
for relative in ('tools/tests', 'src/ax_task_executor', 'src/ax_grasp_planner',
                 'src/ax_perception/scripts'):
    sys.path.insert(0, str(ROOT / relative))
import ros_test_domain
from ax_grasp_planner.publisher import CandidatePublisher
from ax_interfaces.msg import CandidateSetList, SurfaceObservation
from ax_task_executor.local_task_executor import LocalTaskExecutor
from test_c3_message_input import connection, sm

_DOMAIN_STATE = None


def setUpModule():
    """실제 A3 노드를 포함하는 시험이므로 기존 A3 전용 범위와 충돌 검사를 사용합니다."""
    global _DOMAIN_STATE
    _DOMAIN_STATE = ros_test_domain.enter_module_domain(ros_test_domain.A3_DOMAINS, r'^/ax/')


def tearDownModule():
    """이번 A3 연결 시험이 예약한 domain을 반환합니다."""
    ros_test_domain.leave_module_domain(_DOMAIN_STATE)


class A3C3SurfaceHandoffTests(unittest.TestCase):
    """공통 ROS 형식과 전송은 실제이며 작업 대응·IK·충돌 근거는 명시적 시험값입니다."""

    def test_surface_event_reaches_candidate_publisher(self):
        """소스 전용 C2 공식 어댑터를 명시적으로 연결하며 상대 파일은 수정하지 않습니다."""
        # pytest fixture의 원래 준비 함수로 동일한 합성 C2 메시지와 작업 근거를 만든다.
        _, message, context = connection.__wrapped__()
        with tempfile.TemporaryDirectory() as folder:
            rclpy.init(args=['--ros-args', '-p', 'robot_id:=robot_1',
                             '-p', 'name_check_s:=0.0', '-p', 'use_sim_time:=true',
                             '-p', f'lease_db:={folder}/lease.db',
                             '-p', f'execution_db:={folder}/execution.db'])
            self.addCleanup(rclpy.try_shutdown)
            a3 = LocalTaskExecutor()
            self.addCleanup(a3.destroy_node)
            c3 = CandidatePublisher()
            self.addCleanup(c3.destroy_node)
            peer = Node('a3_c3_surface_fixture')
            self.addCleanup(peer.destroy_node)
            executor = SingleThreadedExecutor()
            self.addCleanup(executor.shutdown)
            for node in (a3, c3, peer):
                executor.add_node(node)
            clock_pub = peer.create_publisher(Clock, '/clock', 10)
            surface_pub = peer.create_publisher(
                SurfaceObservation, '/ax/robot_1/perception/surfaces', 50)
            received = []
            peer.create_subscription(CandidateSetList, '/ax/robot_1/manipulation/candidates',
                                     received.append, 10)
            end = time.monotonic() + 5
            while (surface_pub.get_subscription_count() == 0
                   or c3.publisher.get_subscription_count() == 0) and time.monotonic() < end:
                executor.spin_once(timeout_sec=0.02)
            self.assertGreater(surface_pub.get_subscription_count(), 0)
            self.assertGreater(c3.publisher.get_subscription_count(), 0)
            # A3가 있어도 작업 문맥을 자동 추정하지 않는다. 이 시험에서만 제공자를 주입한다.
            a3.test_surface_context = context
            c3.configure_c2_input(lambda observed: a3.test_surface_context, sm.adapt_message)
            clock = Clock()
            stamp = message.stamp_ns + 100_000_000
            clock.clock.sec, clock.clock.nanosec = divmod(stamp, 1_000_000_000)
            end = time.monotonic() + 3
            while c3.get_clock().now().nanoseconds != stamp and time.monotonic() < end:
                clock_pub.publish(clock)
                executor.spin_once(timeout_sec=0.02)
            self.assertEqual(c3.get_clock().now().nanoseconds, stamp)
            surface_pub.publish(message)
            end = time.monotonic() + 3
            while not any(m.meta.valid for m in received) and time.monotonic() < end:
                executor.spin_once(timeout_sec=0.02)
            valid = [m for m in received if m.meta.valid]
            self.assertTrue(valid, c3.last_c2_result)
            self.assertEqual(valid[-1].candidate_sets[0].object_id, 'obj-test-0001')
            self.assertEqual(a3.ledger.accept_count(), 0)  # 후보 게시만으로 물리 명령을 허가하지 않는다.
