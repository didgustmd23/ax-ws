"""ROS 통신 없이 SQLite 원장과 A3 실행 권한의 원자성을 검사합니다."""
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/ax_task_executor'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from ax_interfaces.srv import CheckCommandLease
from ax_task_executor.lease_check import LeaseChecker, LeaseLedger
from ax_task_executor.runtime_authority import RuntimeAuthority
from test_a3_lease_check import tool_request
# rclpy.init을 호출하지 않는다. 원장 검사 때문에 통신 공간을 예약하지 않는다.

class OperationalLedgerTests(unittest.TestCase):
    """Verify a real acceptance record cannot bypass live authorization."""

    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.now = 100.0
        self.authority = RuntimeAuthority('robot_1', lambda: self.now)
        self.ledger = LeaseLedger(Path(self.folder.name) / 'checks.db', 'robot_1')
        self.addCleanup(self.ledger.close)
        self.checker = LeaseChecker('robot_1', 'operational', '', 2.0, self.ledger,
                                    authority=self.authority)
        self.request = tool_request()
        self.authority.begin_assignment_check('check', 'assignment', 3)
        self.authority.confirm_assignment(SimpleNamespace(
            request_id='check', a_session_id=self.authority.session_id, d_session_id='d',
            assignment_generation=3, sequence=1, valid=True, validity_s=2.0))
        self.authority.activate_goal(SimpleNamespace(
            execution_id=self.request.execution_id, assignment_id='assignment',
            assignment_generation=3), self.request.goal_id)
        self.authority.set_lease(self.request.execution_id, self.request.goal_id, 1, 101.5)

    def test_allow_record_and_cached_allow_capped_to_real_deadline(self):
        result = self.checker.check(self.request)
        self.assertTrue(result['allowed'])
        self.assertEqual(result['reason_code'], '')
        self.assertTrue(result['accept_record_id'].startswith('accept-'))
        self.assertEqual(result['valid_for_s'], 1.5)
        self.now = 101.4
        cached = self.checker.check(self.request)
        self.assertAlmostEqual(cached['valid_for_s'], 0.1)
        self.assertEqual(self.ledger.accept_count(), 1)

    def test_cached_allow_rejected_after_revoke(self):
        # [핵심] 예전에 허용한 응답이 장부에 있어도 현재 철회된 명령은 거절해야 합니다.
        self.assertTrue(self.checker.check(self.request)['allowed'])
        self.authority.revoke(self.request.execution_id, self.request.goal_id, 1)
        self.assertEqual(self.checker.check(self.request)['reason_code'], 'LEASE_REVOKED')
        self.assertEqual(self.ledger.accept_count(), 1)

    def test_expiry_goal_end_and_restart_do_not_replay_allow(self):
        self.assertTrue(self.checker.check(self.request)['allowed'])
        self.now = 101.5
        self.assertEqual(self.checker.check(self.request)['reason_code'], 'LEASE_EXPIRED')
        self.authority.finish_goal(self.request.execution_id, self.request.goal_id)
        self.assertEqual(self.checker.check(self.request)['reason_code'], 'LEASE_EXPIRED')
        self.checker.authority = RuntimeAuthority('robot_1', lambda: self.now)
        self.assertEqual(self.checker.check(self.request)['reason_code'], 'LEASE_EXPIRED')

    def test_continue_requires_previous_accept(self):
        self.request.phase = CheckCommandLease.Request.CONTINUE
        self.assertEqual(self.checker.check(self.request)['reason_code'], 'AUTHORITY_INVALID')

    def test_slow_durable_write_cannot_return_expired_allow(self):
        # [핵심] 저장 중 기한이 끝나는 상황입니다. 저장 전 유효했다고 허용을 반환하면 안 됩니다.
        original = self.ledger.check

        def slow_write(*args, **kwargs):
            result = original(*args, **kwargs)
            self.now = 101.5
            return result

        with patch.object(self.ledger, 'check', side_effect=slow_write):
            self.assertEqual(self.checker.check(self.request)['reason_code'], 'LEASE_EXPIRED')

    def test_revoke_waits_until_acceptance_is_recorded(self):
        # [핵심] 수락 저장과 철회가 겹칠 때 순서가 분명하고, 철회 이후 요청은 거절되는지 봅니다.
        entered, release, revoked = threading.Event(), threading.Event(), threading.Event()
        original = self.ledger.check

        def paused_write(*args, **kwargs):
            entered.set()
            if not release.wait(3):
                raise TimeoutError('test did not release acceptance')
            return original(*args, **kwargs)

        result = []
        with patch.object(self.ledger, 'check', side_effect=paused_write):
            worker = threading.Thread(target=lambda: result.append(self.checker.check(self.request)))
            worker.start()
            self.assertTrue(entered.wait(3))

            def revoke():
                self.authority.revoke(self.request.execution_id, self.request.goal_id, 1)
                revoked.set()

            revoker = threading.Thread(target=revoke)
            revoker.start()
            try:
                self.assertFalse(revoked.wait(0.05))
            finally:
                release.set()
                worker.join(3)
                revoker.join(3)
        self.assertTrue(result[0]['allowed'])
        self.assertTrue(revoked.is_set())
        self.assertFalse(self.checker.check(self.request)['allowed'])
