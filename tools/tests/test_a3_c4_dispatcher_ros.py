"""A3, D4 assignment-check publisher, D2 상태, C4 Action의 내부 연결 시험."""

import tempfile
import time
import unittest
from uuid import uuid4
from pathlib import Path

import rclpy
from ax_c4.manipulate_object_server import ManipulateObjectServer
from ax_interfaces.action import ExecuteLocalTask
from ax_interfaces.msg import (
    BudgetGrant, GroupTaskList, GroupTaskStatus, StateMeta, ToolHoldState)
from ax_d4.assignment_publisher import AssignmentPublisher
from ax_task_executor.local_task_executor import LocalTaskExecutor
from ax_task_executor.operational_retract import execution_id as derived_execution_id
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as RosClock


STATE_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL)


class A3C4DispatcherRosTests(unittest.TestCase):
    """운영 policy에서 D4 승인 후 C4 mock 실행과 A3 원장 결과를 확인합니다."""

    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.snapshot_revision = 0
        rclpy.init(args=[
            "a3_c4_dispatcher_ros",
            "--ros-args",
            "-p", "robot_id:=robot_1",
            "-p", "policy:=operational",
            "-p", "name_check_s:=0.0",
            "-p", f"execution_db:={Path(cls.temp.name) / 'execution.sqlite3'}",
            "-p", f"lease_db:={Path(cls.temp.name) / 'lease.sqlite3'}",
            "-p", "mock_execution:=true",
            "-p", "enable_pick_and_place:=true",
        ])
        cls.d4 = AssignmentPublisher()
        cls.c4 = ManipulateObjectServer()
        cls.a3 = LocalTaskExecutor()
        cls.harness = Node("a3_c4_dispatcher_harness")
        cls.task_pub = cls.harness.create_publisher(
            GroupTaskList, "/ax/fleet/tasks", STATE_QOS)
        cls.clock_pub = cls.harness.create_publisher(RosClock, "/clock", 10)
        cls.hold_pub = cls.harness.create_publisher(
            ToolHoldState, "/ax/robot_1/manipulation/hold_state", STATE_QOS)
        cls.hold_sub = cls.harness.create_subscription(
            ToolHoldState, "/ax/robot_1/manipulation/hold_state",
            cls._republish_valid_hold, STATE_QOS)
        cls.client = ActionClient(
            cls.harness, ExecuteLocalTask,
            "/ax/robot_1/executor/execute_local_task")
        cls.executor = MultiThreadedExecutor(num_threads=8)
        for node in (cls.d4, cls.c4, cls.a3, cls.harness):
            cls.executor.add_node(node)

    @classmethod
    def _republish_valid_hold(cls, incoming):
        if not getattr(cls, "valid_evidence", False) or incoming.meta.valid:
            return
        cls.valid_evidence_events += 1
        message = ToolHoldState()
        message.robot_id = incoming.robot_id
        message.object_id = incoming.object_id
        message.state = incoming.state
        message.evidence = "TEST_VALID_COMPLETION_EVIDENCE"
        message.meta.valid = True
        message.meta.validity_reason = "TEST_VALID_COMPLETION_EVIDENCE"
        message.meta.schema_version = 1
        message.meta.source_id = "c4_manipulate_object_server"
        message.meta.source_session_id = cls.c4.session_id
        message.meta.revision = cls.valid_hold_revision
        message.meta.header.stamp = incoming.meta.header.stamp
        cls.valid_hold_revision += 1
        cls.hold_pub.publish(message)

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
            self.clock_pub.publish(
                RosClock(clock=self.harness.get_clock().now().to_msg()))
            self.executor.spin_once(timeout_sec=0.05)
        self.assertTrue(future.done(), "ROS future timed out")
        return future.result()

    def setUp(self):
        self.task_id = "task-" + str(uuid4())
        self.assignment_id = "asg-" + str(uuid4())
        self.root_execution_id = "exec-" + str(uuid4())
        type(self).valid_hold_revision = 100
        type(self).valid_evidence_events = 0
        type(self).valid_evidence = False
        self.task_source_session = "d2-test-session-" + str(uuid4())
        type(self).snapshot_revision += 1
        self.a3.authority.invalidate_assignment()

    def tearDown(self):
        type(self).valid_evidence = False
        self.a3.authority.invalidate_assignment()
        with self.a3.operational.store.lock, self.a3.operational.store.db:
            self.a3.operational.store.db.execute(
                "UPDATE operational SET recovery_hold=0 WHERE robot=?",
                (self.a3.robot_id,))

    def assert_recorded(self, goal):
        record = self.a3.operational.store.lookup(goal.execution.execution_id)
        self.assertIsNotNone(record)
        self.assertIsNotNone(record["result"])

    def publish_assignment(self):
        clock = RosClock(clock=self.harness.get_clock().now().to_msg())
        clock_deadline = time.monotonic() + 5.0
        while (self.a3.get_clock().now().nanoseconds <= 0
               and time.monotonic() < clock_deadline):
            self.clock_pub.publish(clock)
            self.executor.spin_once(timeout_sec=0.05)
        self.assertGreater(self.a3.get_clock().now().nanoseconds, 0,
                           "A3 simulation clock did not become valid")
        deadline = time.monotonic() + 5.0
        while (self.task_pub.get_subscription_count() < 2
               and time.monotonic() < deadline):
            self.executor.spin_once(timeout_sec=0.05)
        self.assertGreaterEqual(self.task_pub.get_subscription_count(), 2,
                                "D4 and A3 task subscribers did not connect")
        message = GroupTaskList()
        message.meta = StateMeta()
        message.meta.header.stamp = self.a3.get_clock().now().to_msg()
        message.meta.schema_version = 1
        message.meta.source_id = "d2_test_producer"
        message.meta.source_session_id = self.task_source_session
        message.meta.revision = type(self).snapshot_revision
        message.meta.valid = True
        message.tasks = [GroupTaskStatus(
            team_id="team_1", task_id=self.task_id, task_revision=1,
            state=GroupTaskStatus.ASSIGNED, assignment_id=self.assignment_id,
            object_id="box-1", manipulator_robot_id="robot_1",
            transporter_robot_id="robot_2", assignment_generation=1,
            transfer_id="transfer-1",
            transfer_state=GroupTaskStatus.TRANSFER_LOCKED)]
        for _ in range(3):
            self.task_pub.publish(message)
            self.executor.spin_once(timeout_sec=0.05)
        deadline = time.monotonic() + 5.0
        while 'tasks' not in self.a3.operational.inputs.values and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
        self.assertIn('tasks', self.a3.operational.inputs.values,
                      "A3 did not receive the D2 task snapshot")

    def make_goal(self, execution_id, task_kind):
        # A3 상위 작업 ID·배정·인계 metadata를 C4가 다시 검증할 수 있도록 채웁니다.
        goal = ExecuteLocalTask.Goal()
        goal.task_kind = task_kind
        goal.peer_robot_id = "robot_2"
        goal.object_id = "box-1"
        goal.source_location_id = "station_src"
        goal.destination_location_id = "station_dst"
        goal.inventory_revision = 1
        goal.source_location_revision = 1
        goal.destination_location_revision = 1
        goal.execution.team_id = "team_1"
        goal.execution.task_id = self.task_id
        goal.execution.task_revision = 1
        goal.execution.assignment_id = self.assignment_id
        goal.execution.assignment_generation = 1
        goal.execution.transfer_id = "transfer-1"
        goal.execution.root_execution_id = self.root_execution_id
        goal.execution.step_key = "load_step"
        goal.execution.operation = (
            "PICK_AND_STOW" if task_kind == ExecuteLocalTask.Goal.PICK_AND_STOW
            else "UNLOAD_AND_PLACE")
        goal.execution.derive_rule_version = "derive-v1"
        goal.execution.execution_id = derived_execution_id(goal.execution, goal.execution.operation)
        # Schema 2 운영 요청: D가 대조한 지도 revision을 A3가 기록·전달한다.
        goal.map_revision = 3
        stamp = self.harness.get_clock().now().to_msg()
        goal.pick_pose.header.frame_id = (
            "map" if task_kind == ExecuteLocalTask.Goal.PICK_AND_STOW
            else "robot_2/cargo_link")
        goal.place_pose.header.frame_id = (
            "robot_2/cargo_link" if task_kind == ExecuteLocalTask.Goal.PICK_AND_STOW
            else "map")
        for pose in (goal.pick_pose, goal.place_pose):
            pose.header.stamp = stamp
            pose.pose.orientation.w = 1.0
        goal.budgets = []
        for child in ("PICK", "PLACE"):
            budget = BudgetGrant()
            budget.budget_grant_id = "budget-" + child.lower() + "-" + execution_id
            budget.kind = "GRASP_ATTEMPT"
            budget.granted_attempts = 1
            budget.allowed_execution_ids = [derived_execution_id(goal.execution, child)]
            budget.time_budget_s = 5.0
            goal.budgets.append(budget)
        return goal

    def run_goal(self, goal, timeout=12.0):
        accepted = self.spin_until(self.client.send_goal_async(goal))
        self.assertTrue(accepted.accepted)
        return self.spin_until(accepted.get_result_async(), timeout=timeout).result

    def test_assignment_check_and_pick_result_are_connected(self):
        self.assertTrue(self.client.wait_for_server(timeout_sec=5.0))
        self.publish_assignment()
        type(self).valid_evidence = True
        goal = self.make_goal("exec-pick", ExecuteLocalTask.Goal.PICK_AND_STOW)
        result = self.run_goal(goal)
        self.assertEqual(
            result.status.outcome, result.status.SUCCEEDED,
            f"{result.status.error_code}: {result.status.detail}; "
            f"valid_evidence_events={type(self).valid_evidence_events}")
        self.assertEqual(result.object_hold_state, ToolHoldState.RELEASED)
        self.assert_recorded(goal)

    def test_missing_completion_evidence_is_uncertain(self):
        self.publish_assignment()
        goal = self.make_goal("exec-uncertain", ExecuteLocalTask.Goal.PICK_AND_STOW)
        result = self.run_goal(goal)
        self.assertEqual(result.status.outcome, result.status.UNCERTAIN)
        self.assertIn("completion evidence unavailable", result.status.detail)
        self.assert_recorded(goal)

    def test_place_result_is_recorded(self):
        self.publish_assignment()
        type(self).valid_evidence = True
        goal = self.make_goal("exec-place", ExecuteLocalTask.Goal.UNLOAD_AND_PLACE)
        result = self.run_goal(goal)
        self.assertEqual(
            result.status.outcome, result.status.SUCCEEDED,
            f"{result.status.error_code}: {result.status.detail}")
        self.assertEqual(result.object_hold_state, ToolHoldState.RELEASED)
        self.assert_recorded(goal)

    def test_duplicate_execution_replays_durable_result(self):
        self.publish_assignment()
        goal = self.make_goal("exec-duplicate", ExecuteLocalTask.Goal.PICK_AND_STOW)
        first = self.run_goal(goal)
        second = self.run_goal(goal)
        self.assertEqual(first.status.outcome, first.status.UNCERTAIN)
        self.assertEqual(second.status.outcome, second.status.UNCERTAIN)
        self.assertEqual(first.status.error_code, second.status.error_code)
        self.assert_recorded(goal)

    def test_c4_failure_is_returned_without_success_inflation(self):
        self.publish_assignment()
        self.c4.mock_execution = False
        goal = self.make_goal("exec-failure", ExecuteLocalTask.Goal.PICK_AND_STOW)
        try:
            result = self.run_goal(goal)
        finally:
            self.c4.mock_execution = True
        self.assertNotEqual(result.status.outcome, result.status.SUCCEEDED)
        self.assert_recorded(goal)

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
