"""D4 assignment-check publisher의 계약 판정 단위 시험."""

import unittest

from ax_d4.assignment_publisher import AssignmentChecker
from ax_interfaces.msg import AssignmentCheckRequest, GroupTaskList, GroupTaskStatus


class D4AssignmentPublisherTests(unittest.TestCase):
    """배정 ID·세대·역할·상태·침묵 만료를 독립적으로 검증합니다."""

    def setUp(self):
        self.checker = AssignmentChecker("d4-session", task_ttl_s=3.0,
                                        validity_s=2.0)
        message = GroupTaskList()
        message.meta.source_session_id = "d2-session"
        message.meta.revision = 4
        message.meta.valid = True
        message.tasks = [GroupTaskStatus(
            assignment_id="asg-1", assignment_generation=2,
            manipulator_robot_id="robot_1", transporter_robot_id="robot_2",
            state=GroupTaskStatus.ASSIGNED)]
        self.checker.update(message, 100.0)

    def request(self, assignment_id="asg-1", generation=2,
                robot_id="robot_1"):
        return AssignmentCheckRequest(
            request_id="request-1", a_session_id="a3-session",
            robot_id=robot_id, assignment_id=assignment_id,
            assignment_generation=generation)

    def test_active_assignment_is_valid(self):
        response = self.checker.check(self.request(), 101.0)
        self.assertTrue(response.valid)
        self.assertEqual(response.assignment_generation, 2)
        self.assertEqual(response.validity_s, 2.0)

    def test_wrong_assignment_or_generation_is_denied(self):
        self.assertEqual(
            self.checker.check(self.request(assignment_id="asg-other"), 101.0).reason_code,
            "ASSIGNMENT_NOT_FOUND")
        self.assertEqual(
            self.checker.check(self.request(generation=3), 101.0).reason_code,
            "ASSIGNMENT_NOT_FOUND")

    def test_stale_d2_state_is_denied(self):
        response = self.checker.check(self.request(), 103.1)
        self.assertFalse(response.valid)
        self.assertEqual(response.reason_code, "TASK_STATE_STALE")


if __name__ == "__main__":
    unittest.main()
