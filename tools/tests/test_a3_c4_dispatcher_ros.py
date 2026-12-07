"""A3, D4 assignment-check publisher, D2 상태, C4 Action의 내부 연결 시험."""

import tempfile
import time
import unittest
from pathlib import Path

import rclpy
from ax_c4.manipulate_object_server import ManipulateObjectServer
from ax_interfaces.action import ExecuteLocalTask
from ax_interfaces.msg import BudgetGrant, GroupTaskList, GroupTaskStatus, StateMeta
from ax_d4.assignment_publisher import AssignmentPublisher
from ax_task_executor.local_task_executor import LocalTaskExecutor
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


STATE_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL)


class A3C4DispatcherRosTests(unittest.TestCase):
    """운영 policy에서 D4 승인 후 C4 mock 실행과 A3 원장 결과를 확인합니다."""

    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        rclpy.init(args=[
            "a3_c4_dispatcher_ros",
            "--ros-args",
            "-p", "robot_id:=robot_1",
            "-p", "policy:=operational",
            "-p", "name_check_s:=0.0",
            "-p", f"execution_db:={Path(cls.temp.name) / 'execution.sqlite3'}",
            "-p", f"lease_db:={Path(cls.temp.name) / 'lease.sqlite3'}",
            "-p", "mock_execution:=true",
        ])
        cls.d4 = AssignmentPublisher()
        cls.c4 = ManipulateObjectServer()
        cls.a3 = LocalTaskExecutor()
        cls.harness = Node("a3_c4_dispatcher_harness")
        cls.task_pub = cls.harness.create_publisher(
            GroupTaskList, "/ax/fleet/tasks", STATE_QOS)
        cls.client = ActionClient(
            cls.harness, ExecuteLocalTask,
            "/ax/robot_1/executor/execute_local_task")
        cls.executor = MultiThreadedExecutor(num_threads=8)
        for node in (cls.d4, cls.c4, cls.a3, cls.harness):
            cls.executor.add_node(node)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        for node in (cls.harness, cls.a3, cls.c4, cls.d4):
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cls.temp.cleanup()

    def spin_until(self, future, timeout=10.0):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
        self.assertTrue(future.done(), "ROS future timed out")
        return future.result()

    def publish_assignment(self):
        message = GroupTaskList()
        message.meta = StateMeta()
        message.meta.header.stamp = self.harness.get_clock().now().to_msg()
        message.meta.schema_version = 1
        message.meta.source_id = "d2_test_producer"
        message.meta.source_session_id = "d2-test-session"
        message.meta.revision = 1
        message.meta.valid = True
        message.tasks = [GroupTaskStatus(
            team_id="team-1", task_id="task-1", task_revision=1,
            state=GroupTaskStatus.ASSIGNED, assignment_id="asg-1",
            object_id="box-1", manipulator_robot_id="robot_1",
            transporter_robot_id="robot_2", assignment_generation=1,
            transfer_id="transfer-1",
            transfer_state=GroupTaskStatus.TRANSFER_LOCKED)]
        for _ in range(3):
            self.task_pub.publish(message)
            self.executor.spin_once(timeout_sec=0.05)

    def make_goal(self, execution_id, task_kind):
        # A3 상위 작업 ID·배정·인계 metadata를 C4가 다시 검증할 수 있도록 채웁니다.
        goal = ExecuteLocalTask.Goal()
        goal.task_kind = task_kind
        goal.peer_robot_id = "robot_2"
        goal.object_id = "box-1"
        goal.execution.team_id = "team-1"
        goal.execution.task_id = "task-1"
        goal.execution.task_revision = 1
        goal.execution.assignment_id = "asg-1"
        goal.execution.assignment_generation = 1
        goal.execution.transfer_id = "transfer-1"
        goal.execution.root_execution_id = "root-1"
        goal.execution.step_key = "load_step"
        goal.execution.operation = (
            "PICK_AND_STOW" if task_kind == ExecuteLocalTask.Goal.PICK_AND_STOW
            else "UNLOAD_AND_PLACE")
        goal.execution.derive_rule_version = "derive-v1"
        goal.execution.execution_id = execution_id
        pose = goal.pick_pose if task_kind == ExecuteLocalTask.Goal.PICK_AND_STOW else goal.place_pose
        pose.header.frame_id = "map" if task_kind == ExecuteLocalTask.Goal.PICK_AND_STOW else "robot_2/cargo_link"
        pose.header.stamp = self.harness.get_clock().now().to_msg()
        pose.pose.orientation.w = 1.0
        budget = BudgetGrant()
        budget.budget_grant_id = "budget-" + execution_id
        budget.kind = "GRASP_ATTEMPT"
        budget.granted_attempts = 1
        budget.allowed_execution_ids = [execution_id]
        budget.time_budget_s = 5.0
        goal.budgets = [budget]
        return goal

    def run_goal(self, goal, timeout=12.0):
        accepted = self.spin_until(self.client.send_goal_async(goal))
        self.assertTrue(accepted.accepted)
        return self.spin_until(accepted.get_result_async(), timeout=timeout).result

    def test_assignment_check_and_pick_result_are_connected(self):
        self.assertTrue(self.client.wait_for_server(timeout_sec=5.0))
        self.publish_assignment()
        result = self.run_goal(self.make_goal("exec-pick", ExecuteLocalTask.Goal.PICK_AND_STOW))
        self.assertEqual(
            result.status.outcome, result.status.SUCCEEDED,
            f"{result.status.error_code}: {result.status.detail}")
        self.assertEqual(result.object_hold_state, 1)
        self.assertIsNotNone(self.a3.store.cached_result("exec-pick"))

    def test_place_result_is_recorded(self):
        self.publish_assignment()
        result = self.run_goal(self.make_goal("exec-place", ExecuteLocalTask.Goal.UNLOAD_AND_PLACE))
        self.assertEqual(result.status.outcome, result.status.SUCCEEDED)
        self.assertIsNotNone(self.a3.store.cached_result("exec-place"))

    def test_duplicate_execution_replays_durable_result(self):
        self.publish_assignment()
        goal = self.make_goal("exec-duplicate", ExecuteLocalTask.Goal.PICK_AND_STOW)
        first = self.run_goal(goal)
        second = self.run_goal(goal)
        self.assertEqual(first.status.outcome, first.status.SUCCEEDED)
        self.assertEqual(second.status.outcome, second.status.SUCCEEDED)
        self.assertEqual(first.status.error_code, second.status.error_code)

    def test_c4_failure_is_returned_without_success_inflation(self):
        self.publish_assignment()
        self.c4.mock_execution = False
        try:
            result = self.run_goal(
                self.make_goal("exec-failure", ExecuteLocalTask.Goal.PICK_AND_STOW))
        finally:
            self.c4.mock_execution = True
        self.assertNotEqual(result.status.outcome, result.status.SUCCEEDED)
        self.assertIsNotNone(self.a3.store.cached_result("exec-failure"))

    def test_cancel_requests_child_goal_and_never_reports_success(self):
        self.publish_assignment()
        original = self.c4._run_one_attempt

        def delayed(*args, **kwargs):
            time.sleep(1.0)
            return original(*args, **kwargs)

        self.c4._run_one_attempt = delayed
        try:
            accepted = self.spin_until(self.client.send_goal_async(
                self.make_goal("exec-cancel", ExecuteLocalTask.Goal.PICK_AND_STOW)))
            self.assertTrue(accepted.accepted)
            cancel = self.spin_until(accepted.cancel_goal_async())
            self.assertTrue(cancel.goals_canceling)
            result = self.spin_until(accepted.get_result_async(), timeout=12.0).result
        finally:
            self.c4._run_one_attempt = original
        self.assertNotEqual(result.status.outcome, result.status.SUCCEEDED)


if __name__ == "__main__":
    unittest.main()
