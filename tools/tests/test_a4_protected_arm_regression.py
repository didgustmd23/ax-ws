"""A4 protected-arm source-level regression tests for Issues #99 and #100.

These tests intentionally inspect the safety/cancellation contract in the C++ node.
The full ROS action integration test still requires an A3 lease server and an A2
FollowJointTrajectory server; the WSL validation command runs this contract suite
alongside the existing ROS tests.
"""

from pathlib import Path
import unittest


SOURCE = Path(__file__).resolve().parents[2] / "src" / "ax_safety" / "src" / "a4" / "protected_arm_server.cpp"


class ProtectedArmRegressionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = SOURCE.read_text(encoding="utf-8")

    def test_issue99_reports_the_actual_failed_safety_condition(self):
        """arm_allowed=true must not hide stale/future timestamp failures."""
        self.assertIn('return fail("ACTUATION_RECEIPT_STALE")', self.source)
        self.assertIn('return fail("ACTUATION_STAMP_FUTURE")', self.source)
        self.assertIn('return fail("SAFETY_STAMP_FUTURE")', self.source)
        self.assertIn('finish(false,"SAFETY_STOP:" + safety_reason)', self.source)
        self.assertIn('RCLCPP_WARN(get_logger(), "A4 protected arm fail-closed stop:', self.source)

    def test_issue99_safety_limits_remain_fail_closed_and_unchanged(self):
        """The original 0.5 s/0.3 s bounds are still enforced, not relaxed."""
        self.assertIn('seconds(safety_received_) > 0.5', self.source)
        self.assertIn('seconds(actuation_received_) > 0.3', self.source)
        self.assertIn('if (age > 0.5) return fail("SAFETY_STAMP_STALE")', self.source)
        self.assertIn('if (act_age > 0.3) return fail("ACTUATION_STAMP_STALE")', self.source)
        self.assertIn('if (!actuation_.arm_allowed) return fail("ARM_NOT_ALLOWED")', self.source)

    def test_issue100_terminal_controller_result_is_not_cancelled(self):
        """A completed controller Goal is marked terminal before finish()."""
        self.assertIn('controller_goal_terminal_ = true;', self.source)
        self.assertIn('if (controller_goal_ && !success && !controller_goal_terminal_)', self.source)
        self.assertIn('result_future_.wait_for(0ms) == std::future_status::ready', self.source)

    def test_issue100_cancel_race_is_contained(self):
        """UnknownGoalHandleError/other cancellation exceptions cannot kill the node."""
        self.assertIn('try {', self.source)
        self.assertIn('controller_->async_cancel_goal(controller_goal_);', self.source)
        self.assertIn('catch (const std::exception &e)', self.source)
        self.assertIn('A4 controller cancel skipped after terminal race', self.source)

    def test_issue111_stop_hold_uses_ros_sim_time(self):
        """D-06 물리 정지 유지시간은 steady tick 시간이 아니어야 한다."""
        self.assertIn('stop_confirm_sim_start_=now().seconds()', self.source)
        self.assertIn('stable_stop_since_sim_', self.source)
        self.assertIn('stop_observations_.front().stamp <= sim_now', self.source)
        self.assertIn('stop_sample_stamp_ - *stable_stop_since_sim_ >= stop_hold_s_', self.source)
        self.assertNotIn('seconds(*stable_stop_since_) >= stop_hold_s_', self.source)


if __name__ == "__main__":
    unittest.main()
