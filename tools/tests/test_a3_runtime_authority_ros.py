"""Operational command checks through SQLite and the actual ROS service."""
# [검사 범위] 실제 A3 ROS 서비스 연결만 검사합니다. 원장 6개는 별도 ledger 파일에 있습니다.
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

# 기록된 담당 domain에서 잠금·그래프 검사를 통과한 뒤에만 ROS 시험을 실행합니다.
import sys as _domain_sys
from pathlib import Path as _DomainPath
_domain_sys.path.insert(0, str(_DomainPath(__file__).resolve().parent))
from kim_ros_test_domain import setUpModule, tearDownModule  # noqa: E402, F401

import rclpy
from ax_interfaces.srv import CheckCommandLease
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/ax_task_executor'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from ax_task_executor.local_task_executor import LocalTaskExecutor  # noqa: E402
from test_a3_lease_check import tool_request  # noqa: E402


class OperationalServiceTests(unittest.TestCase):
    """Check the integrated node defaults to operational and denies fake goals."""

    def test_ros_service_and_assignment_response_connection(self):
        from ax_interfaces.msg import AssignmentCheckResponse

        with tempfile.TemporaryDirectory() as folder:
            rclpy.init(args=['--ros-args', '-p', 'robot_id:=robot_1',
                             '-p', 'name_check_s:=0.0',
                             '-p', f'execution_db:={folder}/executions.db',
                             '-p', f'lease_db:={folder}/checks.db'])
            server = LocalTaskExecutor()
            client = Node('runtime_authority_test_client')
            executor = MultiThreadedExecutor(num_threads=4)
            executor.add_node(server)
            executor.add_node(client)
            spinner = threading.Thread(target=executor.spin, daemon=True)
            spinner.start()
            try:
                self.assertEqual(server.authority.policy, 'operational')
                service = client.create_client(
                    CheckCommandLease, '/ax/robot_1/executor/lease/check_command')
                publisher = client.create_publisher(
                    AssignmentCheckResponse, '/ax/robot_1/executor/assignment_check/response', 100)
                self.assertTrue(service.wait_for_service(timeout_sec=5))

                def check(request):
                    future = service.call_async(request)
                    completed = threading.Event()
                    future.add_done_callback(lambda _: completed.set())
                    self.assertTrue(completed.wait(5))
                    return future.result()

                request = tool_request()
                self.assertEqual(check(request).reason_code, 'ASSIGNMENT_STALE')
                execution = SimpleNamespace(execution_id=request.execution_id,
                                            assignment_id='assignment', assignment_generation=3)
                request_id = server.request_assignment_check(execution)
                reply = AssignmentCheckResponse()
                reply.request_id = request_id
                reply.a_session_id = server.authority.session_id
                reply.d_session_id = 'd-session'
                reply.assignment_generation = 3
                reply.sequence = 1
                reply.valid = True
                reply.validity_s = 2.0
                deadline = time.monotonic() + 1.0
                while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                    time.sleep(0.01)
                publisher.publish(reply)
                while server.authority.assignment is None and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertEqual(server.authority.assignment, ('assignment', 3))
                self.assertEqual(check(tool_request()).reason_code, 'GOAL_MISMATCH')
                server.authority.activate_goal(execution, request.goal_id)
                server.authority.set_lease(execution.execution_id, request.goal_id, 1,
                                           server.authority.clock() + 0.5)
                self.assertTrue(check(tool_request()).allowed)
                server.authority.revoke(execution.execution_id, request.goal_id, 1)
                self.assertEqual(check(tool_request()).reason_code, 'LEASE_REVOKED')
            finally:
                executor.shutdown()
                spinner.join(5)
                client.destroy_node()
                server.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
