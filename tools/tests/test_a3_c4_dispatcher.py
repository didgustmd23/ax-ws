"""A3 PICK/PLACE 요청이 기존 C4 Action 계약으로 변환되는지 검증합니다."""

import unittest

from ax_interfaces.action import ExecuteLocalTask, ManipulateObject
from ax_task_executor.manipulation_dispatcher import ManipulationDispatcher
from rclpy.action import GoalResponse


class A3C4DispatcherTests(unittest.TestCase):
    """작업 종류·pose·execution metadata가 C4 Goal에 보존되는지 확인합니다."""

    def setUp(self):
        self.dispatcher = ManipulationDispatcher.__new__(ManipulationDispatcher)
        request = ExecuteLocalTask.Goal()
        request.task_kind = ExecuteLocalTask.Goal.PICK_AND_STOW
        request.peer_robot_id = "robot_2"
        request.object_id = "box-1"
        request.pick_pose.header.frame_id = "map"
        request.execution.execution_id = "exec-1"
        request.execution.assignment_id = "asg-1"
        request.execution.assignment_generation = 2
        self.request = request

    def test_pick_maps_to_c4_pick_and_preserves_execution(self):
        goal = self.dispatcher._make_goal(self.request)
        self.assertEqual(goal.operation, ManipulateObject.Goal.PICK)
        self.assertEqual(goal.target_pose.header.frame_id, "map")
        self.assertEqual(goal.execution.execution_id, "exec-1")
        self.assertEqual(goal.peer_robot_id, "robot_2")

    def test_unload_maps_to_c4_place_pose(self):
        self.request.task_kind = ExecuteLocalTask.Goal.UNLOAD_AND_PLACE
        self.request.place_pose.header.frame_id = "robot_2/cargo_link"
        goal = self.dispatcher._make_goal(self.request)
        self.assertEqual(goal.operation, ManipulateObject.Goal.PLACE)
        self.assertEqual(goal.target_pose.header.frame_id, "robot_2/cargo_link")

    def test_accept_rejects_missing_execution_or_pose(self):
        self.assertEqual(self.dispatcher.accept(self.request), GoalResponse.ACCEPT)
        self.request.execution.execution_id = ""
        self.assertEqual(self.dispatcher.accept(self.request), GoalResponse.REJECT)


if __name__ == "__main__":
    unittest.main()
