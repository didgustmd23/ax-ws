"""D1 crash/replay/cancellation boundaries without granting any actuation permission."""
import importlib.util
from pathlib import Path
import json
import tempfile
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parents[2] / 'src/ax_navigation/scripts/navigation_execution.py'
spec = importlib.util.spec_from_file_location('navigation_execution', SOURCE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class NavigationExecutionTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.path = Path(self.directory.name) / 'navigation.sqlite'
        self.ledger = module.ExecutionLedger(self.path)
        self.manager = module.NavigationExecution(self.ledger)
        self.request = dict(execution_id='approved-child-id', robot='robot_1',
            assignment_id='assignment-a', assignment_generation=1, x=1., y=2., yaw=0.)

    def tearDown(self):
        self.ledger.close()
        self.directory.cleanup()

    def test_persist_before_send_and_no_replay_after_restart(self):
        sent = []
        def send(row):
            other = module.ExecutionLedger(self.path)
            self.assertEqual(other.get(row['execution_id'])['state'], 'SENDING')
            other.close()
            sent.append(row['goal_uuid'])
        self.manager.submit(send, **self.request)
        self.ledger.close()
        self.ledger = module.ExecutionLedger(self.path)
        self.manager = module.NavigationExecution(self.ledger)
        row = self.manager.submit(send, **self.request)
        self.assertEqual(sent, [row['goal_uuid']])

    def test_arguments_and_assignment_cannot_change(self):
        self.manager.submit(lambda row: None, **self.request)
        for change in (dict(x=3.), dict(assignment_generation=2), dict(robot='robot_2')):
            with self.assertRaises(ValueError):
                self.manager.submit(lambda row: self.fail('resent'), **(self.request | change))

    def test_precise_stop_is_bound_to_new_execution(self):
        self.manager.submit(lambda row: None, precise_stop=True, **self.request)
        with self.assertRaisesRegex(ValueError, 'different arguments'):
            self.manager.submit(lambda row: self.fail('resent'), **self.request)

    def test_legacy_goal_replays_as_a_precise_request_without_resending(self):
        old = self.manager.submit(lambda row: None, **self.request)
        replay = self.manager.submit(lambda row: self.fail('resent'), precise_stop=True, **self.request)
        self.assertEqual(replay['goal_uuid'], old['goal_uuid'])

    def test_destination_profile_is_persisted_and_replays_existing_wait(self):
        old = self.manager.submit(lambda row: None, precise_stop=True, **self.request)
        replay = self.manager.submit(lambda row: self.fail('resent'), precise_stop='destination', **self.request)
        self.assertEqual(replay['goal_uuid'], old['goal_uuid'])
        request = self.request | {'execution_id': 'destination-child', 'robot': 'robot_3'}
        new = self.manager.submit(lambda row: None, precise_stop='destination', **request)
        self.assertEqual(json.loads(new['request'])['precise_stop'], 'destination')

    def test_unknown_send_keeps_robot_reserved(self):
        def fail(row):
            raise RuntimeError('response lost')
        with self.assertRaises(RuntimeError):
            self.manager.submit(fail, **self.request)
        self.assertEqual(self.ledger.get(self.request['execution_id'])['state'], 'UNKNOWN')
        with self.assertRaises(ValueError):
            self.manager.submit(lambda row: None, **(self.request | dict(execution_id='another')))

    def start(self):
        self.manager.submit(lambda row: None, **self.request)
        self.manager.accepted(self.request['execution_id'], True)
        return self.request['execution_id']

    def test_cancel_ack_waits_for_actual_result(self):
        key = self.start()
        self.manager.cancel(key, lambda row: None)
        self.manager.cancel_response(key, True)
        self.assertEqual(self.ledger.get(key)['state'], 'CANCEL_REQUESTED')
        self.manager.result(key, 5)
        self.assertEqual(self.ledger.get(key)['state'], 'CANCELED')

    def test_planned_approach_handoff_consumes_only_matching_cancel(self):
        previous = self.request['execution_id']
        crossing = dict(self.request, execution_id='corridor-pass', x=13.1, y=0.0)
        self.manager.submit(lambda row: None, staging_for=crossing['execution_id'], **self.request)
        self.manager.accepted(previous, True)
        self.manager.cancel(previous, lambda row: None)
        self.manager.result(previous, 5)
        self.assertEqual(self.ledger.held('robot_1')['reason'], 'NAV2_CANCELED')

        def unready():
            raise RuntimeError('A4 not ready')

        with self.assertRaisesRegex(RuntimeError, 'A4 not ready'):
            self.ledger.reserve(**crossing, corridor_handoff=(previous, 'grant-1'), check_ready=unready)
        changed = dict(crossing, assignment_generation=2)
        with self.assertRaisesRegex(ValueError, 'assignment'):
            self.ledger.reserve(**changed, corridor_handoff=(previous, 'grant-1'), check_ready=lambda: None)
        self.assertIsNone(self.ledger.get(crossing['execution_id']))
        self.assertIsNotNone(self.ledger.held('robot_1'))

        row, new = self.ledger.reserve(**crossing, corridor_handoff=(previous, 'grant-1'), check_ready=lambda: None)
        self.assertTrue(new)
        self.assertEqual(json.loads(row['request'])['corridor_grant_id'], 'grant-1')
        self.assertIsNone(self.ledger.held('robot_1'))

    def test_corridor_handoff_preserves_watchdog_hold(self):
        previous = self.request['execution_id']
        self.manager.submit(lambda row: None, staging_for='corridor-pass', **self.request)
        self.manager.accepted(previous, True)
        self.ledger.hold('robot_1', previous, 'FRONT_STALE')
        self.manager.cancel(previous, lambda row: None)
        self.manager.result(previous, 5)
        with self.assertRaisesRegex(ValueError, 'safety hold'):
            self.ledger.reserve(**dict(self.request, execution_id='corridor-pass'),
                                corridor_handoff=(previous, 'grant-1'), check_ready=lambda: None)
        self.assertEqual(self.ledger.held('robot_1')['reason'], 'FRONT_STALE')

    def test_arrival_is_not_stopped(self):
        key = self.start()
        self.manager.result(key, 4)
        self.assertEqual(self.ledger.get(key)['state'], 'ARRIVED')
        with self.assertRaises(ValueError):
            self.manager.result(key, 6)

    def test_rejected_cancel_and_aborted_goal(self):
        key = self.start()
        self.manager.cancel(key, lambda row: None)
        self.manager.cancel_response(key, False)
        self.assertEqual(self.ledger.get(key)['state'], 'ACTIVE')
        self.manager.result(key, 6, error_code=42, error_msg='planner timed out')
        self.assertEqual(self.ledger.get(key)['state'], 'ABORTED')
        self.assertIn('planner timed out', self.ledger.get(key)['detail'])

    def test_invalid_goal_does_not_reserve(self):
        with self.assertRaises(ValueError):
            self.manager.submit(lambda row: self.fail('sent'), **(self.request | dict(x=float('nan'))))
        self.assertIsNone(self.ledger.get(self.request['execution_id']))

    def test_prepared_crash_is_not_resent(self):
        self.ledger.reserve(**self.request)
        self.manager.submit(lambda row: self.fail('resent'), **self.request)

    def approval(self, **override):
        release = SimpleNamespace(state=3, RELEASED=3, hold_id='release-1',
                                  scope_robot_ids=['robot_1'], recovery_context_id='context')
        grant = SimpleNamespace(kind='NAV_RETRY', recovery_context_id='context',
            budget_grant_id='budget-1', allowed_execution_ids=['retry-1', 'retry-2'],
            granted_attempts=2, time_budget_s=10.)
        return module.RetryApproval.from_dispatch('robot_1', self.request['execution_id'],
            override.get('release', release), override.get('grant', grant), 110.)

    def submit_retry(self, approval, *, key='retry-1', boot=100., send=None, **changes):
        with patch.object(module.time, 'clock_gettime', return_value=boot, create=True), \
             patch.object(module.time, 'CLOCK_BOOTTIME', 7, create=True), \
             patch.object(module.Path, 'read_text', return_value='test-boot'):
            return self.manager.submit(send or (lambda row: None), retry=approval,
                **(self.request | dict(execution_id=key) | changes))

    def test_retry_rejects_unrelated_release_and_grant(self):
        release = SimpleNamespace(state=1, RELEASED=3, hold_id='release-1',
                                  scope_robot_ids=['robot_1'], recovery_context_id='context')
        for field, value in [('state', 1), ('hold_id', ''), ('scope_robot_ids', ['robot_2']),
                             ('recovery_context_id', 'other-context')]:
            invalid = SimpleNamespace(**(vars(release) | dict(state=3) | {field: value}))
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.approval(release=invalid)
        grant = SimpleNamespace(kind='NAV_RETRY', recovery_context_id='context',
            budget_grant_id='budget-1', allowed_execution_ids=['retry-1'],
            granted_attempts=1, time_budget_s=5.)
        for field, value in [('kind', 'RECOVERY_MOVE'), ('granted_attempts', 0),
                             ('allowed_execution_ids', []), ('time_budget_s', float('inf'))]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.approval(grant=SimpleNamespace(**(vars(grant) | {field: value})))

    def test_retry_cannot_skip_terminal_assignment_goal_or_deadline(self):
        key = self.start()
        approval = self.approval()
        self.ledger.hold('robot_1', key, 'LOCALIZATION_INVALID')
        with self.assertRaises(ValueError):
            self.submit_retry(approval)
        self.manager.result(key, 5)
        for change in (dict(assignment_generation=2), dict(x=3.), dict(key='ungranted'), dict(boot=110.)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.submit_retry(approval, **change)
        self.assertEqual(self.ledger.held('robot_1')['reason'], 'LOCALIZATION_INVALID')
        self.assertIsNone(self.ledger.get('retry-1'))

    def test_explicit_retry_record_survives_restart_and_duplicate(self):
        key = self.start()
        self.manager.result(key, 6)
        with self.assertRaises(ValueError):
            self.manager.submit(lambda row: self.fail('ordinary bypass'),
                **(self.request | dict(execution_id='unreserved')))
        approval = self.approval()
        sent = []
        row = self.submit_retry(approval, send=lambda item: sent.append(item['goal_uuid']))
        self.assertNotEqual(row['goal_uuid'], self.ledger.get(key)['goal_uuid'])
        self.ledger.close()
        self.ledger = module.ExecutionLedger(self.path)
        self.manager = module.NavigationExecution(self.ledger)
        self.assertIsNone(self.ledger.held('robot_1'))
        same = self.submit_retry(approval, send=lambda item: self.fail('duplicate after restart'))
        self.assertEqual(sent, [same['goal_uuid']])

    def test_existing_w3_aborted_route_is_held_on_reopen(self):
        key = self.start()
        # W3 stored the terminal status without inserting a hold on Nav2 failure.
        self.ledger.transition(key, 'ACTIVE', 'ABORTED', 'NAV2_STATUS_6')
        self.ledger.close()
        self.ledger = module.ExecutionLedger(self.path)
        self.assertEqual(self.ledger.held('robot_1')['execution_id'], key)

    def test_failed_reservation_restores_hold_and_budget_atomically(self):
        self.manager.result(self.start(), 6)
        self.ledger.db.execute("""CREATE TEMP TRIGGER fail_retry_insert BEFORE INSERT ON executions
            BEGIN SELECT RAISE(ABORT, 'injected failure'); END""")
        with self.assertRaisesRegex(module.sqlite3.IntegrityError, 'injected failure'):
            self.submit_retry(self.approval())
        self.assertEqual(self.ledger.held('robot_1')['reason'], 'NAV2_ABORTED')
        self.assertIsNone(self.ledger.retry_deadline('retry-1'))
        self.ledger.db.execute('DROP TRIGGER fail_retry_insert')
        self.assertEqual(self.submit_retry(self.approval())['state'], 'SENDING')

    def test_rejected_retry_keeps_hold_and_does_not_refund_attempt(self):
        key = self.start()
        self.manager.result(key, 6)
        approval = replace(self.approval(), attempts=1)
        self.submit_retry(approval)
        self.manager.accepted('retry-1', False)
        self.assertEqual(self.ledger.held('robot_1')['reason'], 'NAV2_RETRY_REJECTED')
        with self.assertRaisesRegex(ValueError, 'exhausted'):
            self.submit_retry(replace(approval, previous_id='retry-1', hold_id='release-2'),
                              key='retry-2')

    def test_consumed_grant_and_reissued_deadline_cannot_authorize_again(self):
        key = self.start()
        self.manager.result(key, 6)
        approval = self.approval()
        self.submit_retry(approval)
        self.manager.accepted('retry-1', True)
        self.manager.result('retry-1', 6)
        next_approval = replace(approval, previous_id='retry-1')
        with self.assertRaisesRegex(ValueError, 'release was already used'):
            self.submit_retry(next_approval, key='retry-2')
        next_approval = replace(next_approval, hold_id='release-2', deadline=500.)
        with self.assertRaisesRegex(ValueError, 'expired'):
            self.submit_retry(next_approval, key='retry-2', boot=111.)
        with self.assertRaisesRegex(ValueError, 'terms'):
            self.submit_retry(replace(next_approval, attempts=3), key='retry-2')
        self.assertEqual(self.ledger.held('robot_1')['execution_id'], 'retry-1')

    def test_lost_response_can_only_be_reconciled_by_terminal_result(self):
        def fail(row):
            raise RuntimeError('transport failed')
        key = self.request['execution_id']
        with self.assertRaises(RuntimeError):
            self.manager.submit(fail, **self.request)
        with self.assertRaises(ValueError):
            self.ledger.record_result(key, 0, reconciled=True)
        self.assertEqual(self.ledger.get(key)['state'], 'UNKNOWN')
        self.ledger.record_result(key, 5, reconciled=True)
        self.ledger.record_result(key, 5, reconciled=True)
        self.assertEqual(self.ledger.held('robot_1')['execution_id'], key)
        with self.assertRaises(ValueError):
            self.ledger.record_result(key, 4, reconciled=True)


if __name__ == '__main__':
    unittest.main()
