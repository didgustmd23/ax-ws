"""ROS-independent D1 expiry, pending-acceptance and persistent hold boundaries."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

SCRIPTS = Path(__file__).resolve().parents[2] / 'src/ax_navigation/scripts'
def load(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

watchdog = load('navigation_watchdog')
execution = load('navigation_execution')


class WatchdogTest(unittest.TestCase):
    def ready(self, **kwargs):
        guard = watchdog.InputWatchdog(**kwargs)
        for source in guard.LIMITS:
            guard.observe(source, 10., 100.)
        return guard

    def test_missing_and_healthy(self):
        self.assertEqual(watchdog.InputWatchdog().reason(10, 100), 'LOCALIZATION_MISSING')
        self.assertEqual(self.ready().reason(10, 100), '')

    def test_each_input_can_expire(self):
        for source in watchdog.InputWatchdog.LIMITS:
            guard = self.ready()
            guard.observe(source, 8., 100.)
            self.assertEqual(guard.reason(10, 100), source.upper() + '_STALE')

    def test_receive_timeout_even_when_sim_clock_paused(self):
        self.assertEqual(self.ready().reason(10, 101.1), 'LOCALIZATION_STALE')

    def test_scan_receive_timeout_can_be_calibrated_without_relaxing_stamp_age(self):
        self.assertEqual(self.ready().reason(10.1, 100.842), 'FRONT_STALE')
        self.assertEqual(self.ready(scan_receive_timeout_s=.9).reason(10.1, 100.842), '')
        self.assertEqual(self.ready(scan_receive_timeout_s=.9).reason(10.51, 100.842), 'FRONT_STALE')
        self.assertEqual(self.ready(scan_receive_timeout_s=.9).reason(10.1, 100.91), 'FRONT_STALE')

    def test_repeated_scan_stamp_does_not_extend_receive_timeout(self):
        guard = self.ready(scan_receive_timeout_s=.9)
        guard.observe('front', 10., 100.75)
        guard.observe('rear', 10.15, 100.75)
        self.assertEqual(guard.reason(10.2, 100.91), 'FRONT_STALE')

    def test_replayed_old_stamp_does_not_refresh(self):
        guard = self.ready()
        guard.observe('front', 9., 100.)
        self.assertEqual(guard.reason(10, 100), 'FRONT_STALE')

    def test_invalid_and_future_input(self):
        guard = self.ready()
        guard.observe('localization', 10, 100, False)
        self.assertEqual(guard.reason(10, 100), 'LOCALIZATION_INVALID')
        for bad in (11., float('nan'), 0.):
            guard = self.ready()
            guard.observe('rear', bad, 100)
            self.assertIn('TIME_INVALID', guard.reason(10, 100))

    def test_clock_rewind_invalidates_all_inputs(self):
        guard = self.ready()
        guard.reason(10, 100)
        self.assertEqual(guard.reason(9, 100), 'ROS_TIME_REWIND')
        self.assertEqual(guard.reason(9, 100), 'LOCALIZATION_MISSING')

    def test_sim_input_waits_for_clock_and_retains_original_receipt_time(self):
        guard = self.ready()
        guard.observe('localization', 10.1, 100.05, sim_now=10.02)
        self.assertEqual(guard.reason(10.02, 100.05), '')
        self.assertEqual(guard.samples['localization'][0], 10.)
        self.assertEqual(guard.reason(10.1, 100.10), '')
        self.assertEqual(guard.samples['localization'][:2], (10.1, 100.05))

    def test_future_scan_does_not_extend_old_sample_and_invalid_input_clears_queue(self):
        guard = self.ready()
        guard.observe('front', 10.1, 100.48, sim_now=10.02)
        self.assertEqual(guard.reason(10.02, 100.51), 'FRONT_STALE')
        guard.observe('front', 10.02, 100.52, False, sim_now=10.02)
        self.assertEqual(guard.reason(10.1, 100.53), 'FRONT_INVALID')

    def test_sim_input_cannot_start_navigation_from_future_or_survive_clock_rewind(self):
        guard = watchdog.InputWatchdog()
        guard.observe('localization', 10.1, 100., sim_now=10.0)
        self.assertEqual(guard.reason(10.0, 100.), 'LOCALIZATION_TIME_INVALID')
        self.assertEqual(guard.reason(9., 100.1), 'ROS_TIME_REWIND')
        self.assertEqual(guard.reason(10.1, 100.2), 'LOCALIZATION_MISSING')
        guard.observe('localization', 12., 100.2, sim_now=10.1)
        self.assertEqual(guard.reason(10.1, 100.2), 'LOCALIZATION_TIME_INVALID')

    def test_persistent_first_cause_blocks_new_goals_after_cancel(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'ledger.sqlite'
            ledger = execution.ExecutionLedger(path)
            manager = execution.NavigationExecution(ledger)
            request = dict(execution_id='e1', robot='robot_1', assignment_id='a1',
                           assignment_generation=1, x=1., y=0., yaw=0.)
            manager.submit(lambda row: None, **request)
            manager.accepted('e1', True)
            ledger.hold('robot_1', 'e1', 'FRONT_STALE')
            ledger.hold('robot_1', 'e1', 'LOCALIZATION_INVALID')
            manager.cancel('e1', lambda row: None)
            manager.result('e1', 5)
            ledger.close()
            ledger = execution.ExecutionLedger(path)
            try:
                self.assertEqual(ledger.held('robot_1')['reason'], 'FRONT_STALE')
                with self.assertRaises(ValueError):
                    ledger.reserve(**(request | dict(execution_id='e2')))
            finally:
                ledger.close()

    def test_terminal_result_after_safety_cancel_rejection_preserves_hold(self):
        with tempfile.TemporaryDirectory() as directory:
            ledger = execution.ExecutionLedger(Path(directory) / 'ledger.sqlite')
            try:
                manager = execution.NavigationExecution(ledger)
                request = dict(execution_id='e1', robot='robot_1', assignment_id='a1',
                               assignment_generation=1, x=1., y=0., yaw=0.)
                original = manager.submit(lambda row: None, **request)
                manager.accepted('e1', True)
                ledger.hold('robot_1', 'e1', 'FRONT_STALE')
                manager.cancel('e1', lambda row: None)
                manager.cancel_response('e1', accepted=False)
                ledger.transition('e1', 'ACTIVE', 'UNKNOWN', 'INPUT_CANCEL_REJECTED')
                with self.assertRaisesRegex(ValueError, 'conflicts'):
                    manager.result('e1', 0)
                manager.result('e1', 4)
                terminal = ledger.get('e1')
                self.assertEqual(terminal['state'], 'ARRIVED')
                self.assertEqual(terminal['goal_uuid'], original['goal_uuid'])
                self.assertEqual(ledger.held('robot_1')['reason'], 'FRONT_STALE')
                with self.assertRaisesRegex(ValueError, 'Robot held'):
                    ledger.reserve(**(request | dict(execution_id='e2')))
            finally:
                ledger.close()


if __name__ == '__main__':
    unittest.main()
