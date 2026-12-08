"""C4 실제 ROS2 Action 경로의 D2 배정·모의 보유 검증.

이 시험은 C4 ActionServer/ActionClient를 실제로 연결한다. D2 publisher 자체는
운영 토픽 remap을 거부하므로, D2가 발행하는 GroupTaskList 계약 메시지만
동일한 운영 토픽에 주입한다.
"""

import time
from dataclasses import replace
import json

import rclpy
from ax_interfaces.action import ManipulateObject, ProtectedArmTrajectory
from ax_interfaces.msg import (
    BudgetGrant,
    AttachState,
    GroupTaskList,
    GroupTaskStatus,
    StateMeta,
    ToolHoldState,
)
from ax_interfaces.srv import ToolCommand
from ax_c4.manipulate_object_server import ManipulateObjectServer
from ax_c4.c4_state_machine import LeaseGrant
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient, ActionServer
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState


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


def test_start_pose_uses_the_newest_joint_sample_covered_by_clock():
    rclpy.init(args=[])
    server = ManipulateObjectServer()
    try:
        now = server.get_clock().now()
        recent = JointState(name=['test_joint'], position=[0.1], velocity=[0.0])
        recent.header.stamp = (now - Duration(seconds=.05)).to_msg()
        server._on_joints(recent)
        future = JointState(name=['test_joint'], position=[0.2], velocity=[0.2])
        future.header.stamp = (now + Duration(seconds=1.0)).to_msg()
        server._on_joints(future)
        assert server._arm_at_start(['test_joint'], [0.1])
        future.header.stamp = server.get_clock().now().to_msg()
        server._on_joints(future)
        assert not server._arm_at_start(['test_joint'], [0.1])
    finally:
        server.destroy_node()
        rclpy.try_shutdown()


def test_attach_samples_wait_for_clock_without_crossing_a_state_revision():
    rclpy.init(args=[])
    server = ManipulateObjectServer()
    try:
        now = server.get_clock().now()
        early = AttachState(robot_id='robot_1', attached=False)
        early.meta = StateMeta(schema_version=1, source_id='a2_test', source_session_id='attach-test',
                               revision=1, valid=True)
        early.meta.header.stamp = (now - Duration(seconds=.05)).to_msg()
        server._on_attach(early)
        future = AttachState(robot_id='robot_1', attached=False)
        future.meta = StateMeta(schema_version=1, source_id='a2_test', source_session_id='attach-test',
                                revision=1, valid=True)
        future.meta.header.stamp = (now + Duration(seconds=1.0)).to_msg()
        server._on_attach(future)
        assert server._verify_attach('box_dev_1', False)[0]
        attached = AttachState(robot_id='robot_1', object_id='box_dev_1', attached=True)
        attached.meta = StateMeta(schema_version=1, source_id='a2_test', source_session_id='attach-test',
                                  revision=2, valid=True)
        attached.meta.header.stamp = (now + Duration(seconds=1.1)).to_msg()
        server._on_attach(attached)
        assert not server._verify_attach('box_dev_1', False)[0]
    finally:
        server.destroy_node()
        rclpy.try_shutdown()


def test_verified_catalog_connects_non_mock_c4_to_a4_and_a2(tmp_path):
    path = tmp_path / 'trajectories.json'
    execution_id = 'verified-pick-test'
    place_id = 'verified-place-test'
    mismatch_id = 'verified-mismatch-test'
    pick_entry = {
        'object_id': 'box_dev_1', 'operation': 'PICK',
        'target': {'frame_id': 'map', 'position': [0, 0, 0], 'orientation': [0, 0, 0, 1]},
        'joint_names': ['test_joint'], 'start_positions': [0.1],
        'points': [{'positions': [0.11], 'time_ms': 250}],
    }
    place_entry = dict(pick_entry, operation='PLACE', start_positions=[0.11],
                       points=[{'positions': [0.12], 'time_ms': 250}])
    path.write_text(json.dumps({'approved': True, 'executions': {
        execution_id: pick_entry, place_id: place_entry, mismatch_id: pick_entry}}), encoding='utf-8')
    rclpy.init(args=['--ros-args', '-p', f'verified_trajectories_file:={path}'])
    server, harness = ManipulateObjectServer(), ContractHarness()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(server)
    executor.add_node(harness)
    arm, tool, lease_requests = [], [], []
    pending_state = [('', False)]
    joint_position = [0.1]
    joints = harness.create_publisher(JointState, '/ax/robot_1/joint_states',
                                      rclpy.qos.qos_profile_sensor_data)
    attach = harness.create_publisher(AttachState, '/ax/robot_1/manipulation/attach_state', STATE_QOS)
    def grant_lease(goal, execution, kind=None):
        lease_requests.append(kind)
        return LeaseGrant('test-request', goal.goal_id, goal.execution_id, 1, True, 2.)

    server._request_lease = grant_lease

    def arm_execution(handle):
        arm.append(handle.request)
        if len(arm) == 1:
            time.sleep(5.1)
        joint_position[:] = handle.request.trajectory.points[-1].positions
        response = ProtectedArmTrajectory.Result()
        response.status.outcome = response.status.SUCCEEDED
        handle.succeed()
        return response

    def tool_command(request, response):
        tool.append(request.command)
        pending_state.append((request.object_id, request.command == ToolCommand.Request.ATTACH))
        response.accepted = True
        return response

    def publish_feedback():
        msg = JointState(name=['test_joint'], position=joint_position, velocity=[0.])
        msg.header.stamp = harness.get_clock().now().to_msg()
        joints.publish(msg)
        if pending_state:
            object_id, attached = pending_state[-1]
            state = AttachState(robot_id='robot_1', object_id=object_id if attached else '',
                                attached=attached)
            state.meta = StateMeta(schema_version=1, source_id='a2_test', source_session_id='attach-test',
                                   revision=len(pending_state), valid=True)
            state.meta.header.stamp = msg.header.stamp
            attach.publish(state)

    arm_server = ActionServer(harness, ProtectedArmTrajectory,
                              '/ax/robot_1/arm/execute_trajectory', arm_execution)
    harness.create_service(ToolCommand, '/ax/robot_1/manipulation/tool_command', tool_command)
    feedback = harness.create_timer(.025, publish_feedback)
    try:
        assert harness.client.wait_for_server(timeout_sec=4.)
        harness.publish_task()
        spin_for(executor, harness, .4)
        unavailable = send(executor, harness, harness.goal(execution_id='unknown'))
        assert unavailable.status.error_code == 'TRAJECTORY_UNAVAILABLE'
        assert not arm and not tool
        mismatch = harness.goal(execution_id=mismatch_id)
        mismatch.target_pose.pose.position.x = 0.1
        assert send(executor, harness, mismatch).status.error_code == 'TRAJECTORY_UNAVAILABLE'
        assert not arm and not tool
        harness.publish_task()
        spin_for(executor, harness, .1)
        pick = harness.goal(execution_id=execution_id)
        pick.budgets[0].time_budget_s = 7.0
        result = send(executor, harness, pick)
        assert result.status.outcome == result.status.SUCCEEDED, result.status
        assert result.object_hold_state == ToolHoldState.HELD
        assert len(arm) == 1 and list(arm[0].trajectory.points[0].positions) == [0.11]
        assert tool == [ToolCommand.Request.ATTACH]
        assert len(lease_requests) >= 4
        harness.publish_task()
        spin_for(executor, harness, .1)
        pick.target_pose.pose.position.x = 0.1
        duplicate = send(executor, harness, pick)
        assert duplicate.status.error_code == 'DUPLICATE_REQUEST'
        assert len(arm) == 1 and tool == [ToolCommand.Request.ATTACH]
        harness.publish_task()
        spin_for(executor, harness, .1)
        place = harness.goal(execution_id=place_id)
        place.operation = ManipulateObject.Goal.PLACE
        place.execution.operation = 'PLACE'
        result = send(executor, harness, place)
        assert result.status.outcome == result.status.SUCCEEDED, result.status
        assert result.object_hold_state == ToolHoldState.RELEASED
        assert len(arm) == 2 and list(arm[-1].trajectory.points[-1].positions) == [0.12]
        assert tool == [ToolCommand.Request.ATTACH, ToolCommand.Request.RELEASE]
        spin_for(executor, harness, .7)
        assert harness.hold_messages[-1].meta.valid
        assert harness.hold_messages[-1].state == ToolHoldState.RELEASED
        feedback.cancel()
        spin_for(executor, harness, .7)
        assert not harness.hold_messages[-1].meta.valid
    finally:
        executor.shutdown(timeout_sec=4.)
        arm_server.destroy()
        harness.destroy_node()
        server.destroy_node()
        rclpy.try_shutdown()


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
