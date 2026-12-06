"""C4 실제 ROS2 Action 경로의 D2 배정·모의 보유 검증.

이 시험은 C4 ActionServer/ActionClient를 실제로 연결한다. D2 publisher 자체는
운영 토픽 remap을 거부하므로, D2가 발행하는 GroupTaskList 계약 메시지만
동일한 운영 토픽에 주입한다.
"""

import time
from dataclasses import replace

import rclpy
from ax_interfaces.action import ManipulateObject
from ax_interfaces.msg import (
    BudgetGrant,
    GroupTaskList,
    GroupTaskStatus,
    StateMeta,
    ToolHoldState,
)
from ax_c4.manipulate_object_server import ManipulateObjectServer
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


STATE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class ContractHarness(Node):
    def __init__(self):
        super().__init__("c4_action_contract_harness")
        self.tasks_pub = self.create_publisher(GroupTaskList, "/ax/fleet/tasks", STATE_QOS)
        self.hold_messages = []
        self.create_subscription(
            ToolHoldState,
            "/ax/robot_1/manipulation/hold_state",
            self.hold_messages.append,
            STATE_QOS,
        )
        self.client = ActionClient(
            self, ManipulateObject, "/ax/robot_1/manipulation/execute")

    def publish_task(self, *, valid=True):
        message = GroupTaskList()
        message.meta = StateMeta()
        message.meta.header.stamp = self.get_clock().now().to_msg()
        message.meta.schema_version = 1
        message.meta.source_id = "d2_dev_mock:test"
        message.meta.source_session_id = "d2-test-session"
        message.meta.revision = 1
        message.meta.valid = valid
        message.meta.validity_reason = "" if valid else "TEST_INVALID"
        task = GroupTaskStatus()
        task.team_id = "team_dev"
        task.task_id = "task_dev_1"
        task.task_revision = 1
        task.state = GroupTaskStatus.ASSIGNED
        task.object_id = "box_dev_1"
        task.manipulator_robot_id = "robot_1"
        task.transporter_robot_id = "robot_2"
        task.assignment_generation = 1
        task.transfer_id = "task_dev_1_xfer_src"
        task.transfer_state = GroupTaskStatus.TRANSFER_LOCKED
        message.tasks = [task]
        self.tasks_pub.publish(message)

    def goal(self, *, peer="robot_2", execution_id="exec-ros-1"):
        goal = ManipulateObject.Goal()
        goal.peer_robot_id = peer
        goal.execution.execution_id = execution_id
        goal.execution.operation = "PICK"
        goal.execution.assignment_id = "asg_dev_1"
        goal.execution.task_revision = 1
        goal.execution.root_execution_id = "root_task_dev_1"
        goal.execution.step_key = "load_pick_and_stow"
        goal.execution.derive_rule_version = "d2-v1"
        goal.execution.attempt_index = 0
        goal.execution.task_id = "task_dev_1"
        goal.execution.assignment_generation = 1
        goal.execution.transfer_id = "task_dev_1_xfer_src"
        goal.object_id = "box_dev_1"
        goal.operation = ManipulateObject.Goal.PICK
        goal.target_pose = PoseStamped()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = self.get_clock().now().to_msg()
        goal.target_pose.pose.orientation.w = 1.0
        budget = BudgetGrant()
        budget.budget_grant_id = "budget-1"
        budget.kind = "GRASP_ATTEMPT"
        budget.granted_attempts = 1
        budget.allowed_execution_ids = [execution_id]
        budget.time_budget_s = 5.0
        goal.budgets = [budget]
        return goal


def spin_for(executor, node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)


def send(executor, harness, goal):
    accepted = harness.client.send_goal_async(goal)
    rclpy.spin_until_future_complete(harness, accepted, executor=executor, timeout_sec=5.0)
    handle = accepted.result()
    if handle is None or not handle.accepted:
        raise AssertionError("Action goal was not accepted by the C4 server")
    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(
        harness, result_future, executor=executor, timeout_sec=8.0)
    result = result_future.result()
    if result is None:
        raise AssertionError("Action result was not received")
    return result.result


def main():
    rclpy.init(args=[
        "c4_action_contract_ros",
        "--ros-args",
        "-p",
        "mock_execution:=true",
        "-p",
        "robot_id:=robot_1",
    ])
    server = None
    harness = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        server = ManipulateObjectServer()
        # /mnt/d의 ROS Python 시작 지연이 개발용 1.5 s mock lease를
        # 시험 전 만료시키지 않도록 harness에서만 lease 시간을 늘린다.
        request_lease = server._request_lease

        def long_mock_lease(goal, execution, kind=None):
            grant = request_lease(goal, execution, kind)
            return None if grant is None else replace(grant, lease_s=10.0)

        server._request_lease = long_mock_lease
        harness = ContractHarness()
        executor.add_node(server)
        executor.add_node(harness)
        if not harness.client.wait_for_server(timeout_sec=5.0):
            raise AssertionError("C4 ActionServer did not become available")

        harness.publish_task()
        spin_for(executor, harness, 0.3)
        valid = send(executor, harness, harness.goal())
        assert valid.status.outcome == valid.status.SUCCEEDED, valid.status.error_code
        assert valid.object_hold_state == 1
        spin_for(executor, harness, 0.2)
        assert harness.hold_messages, "no ToolHoldState received"
        first_hold_count = len(harness.hold_messages)
        spin_for(executor, harness, 0.25)
        republished = harness.hold_messages[first_hold_count - 1:]
        assert len(republished) >= 2, "hold_state was not republished at 10 Hz"
        assert all(message.state == 1 for message in republished)
        assert all(not message.meta.valid for message in republished)
        assert all(message.meta.revision == 1 for message in republished)
        assert all(message.meta.source_session_id == server.session_id
                   for message in republished)
        assert all(
            message.meta.header.stamp.sec > 0
            or message.meta.header.stamp.nanosec > 0
            for message in republished)

        mismatch = send(
            executor, harness,
            harness.goal(peer="robot_3", execution_id="exec-ros-mismatch"),
        )
        assert mismatch.status.outcome == mismatch.status.FAILED
        assert mismatch.status.error_code == "PRECONDITION_FAILED"

        harness.publish_task(valid=False)
        spin_for(executor, harness, 0.2)
        missing = send(
            executor, harness,
            harness.goal(execution_id="exec-ros-invalid"),
        )
        assert missing.status.outcome == missing.status.FAILED
        assert missing.status.error_code == "PRECONDITION_FAILED"

        harness.publish_task(valid=True)
        spin_for(executor, harness, 0.2)
        spin_for(executor, harness, 3.2)
        expired = send(
            executor, harness,
            harness.goal(execution_id="exec-ros-expired"),
        )
        assert expired.status.outcome == expired.status.FAILED
        assert expired.status.error_code == "PRECONDITION_FAILED"
        print("C4 ROS ACTION CONTRACT: PASS")
    finally:
        if harness is not None:
            executor.remove_node(harness)
            harness.destroy_node()
        if server is not None:
            executor.remove_node(server)
            server.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
