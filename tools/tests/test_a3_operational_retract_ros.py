"""실제 A3 Action과 가짜 D2/D4/A4의 연결·관절 확인·취소·중복 방어를 검증합니다."""

from copy import deepcopy
import hashlib
import sqlite3
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from uuid import uuid4

from ax_interfaces.action import ExecuteLocalTask, ManipulateObject, ProtectedArmTrajectory
from ax_interfaces.msg import ActuationState, AssignmentCheckRequest, AssignmentCheckResponse
from ax_interfaces.msg import AttemptUsage, BudgetGrant, GroupTaskList, GroupTaskStatus
from ax_interfaces.msg import ExecutionLeaseGrant, ExecutionLeaseRequest
from ax_interfaces.msg import LoadState, ResultStatus, RobotTaskStatus, ToolHoldState
from ax_interfaces.srv import CheckCommandLease
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import Header

ROOT = Path(__file__).resolve().parents[2]
for relative in ('src/ax_task_executor', 'src/ax_d4', 'tools/tests'):
    sys.path.insert(0, str(ROOT / relative))
from a3_operational_helpers import retract_goal, stamp_meta, tasks_for
import ros_test_domain
from ax_task_executor.local_task_executor import LocalTaskExecutor
from ax_task_executor.arm_retraction import RetractionEvidence
from ax_task_executor.operational_retract import checked_request, execution_id
from ax_fleet_manager.a3_port import A3ActionPort
from ax_fleet_manager.group_events import CommandIntent, GoalResponse as D2GoalResponse, StepResult

STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
_DOMAIN_STATE = None


def setUpModule():
    """기존 A3 전용 범위만 예약하며 같은 운영 이름이 이미 있으면 실행하지 않습니다."""
    global _DOMAIN_STATE
    _DOMAIN_STATE = ros_test_domain.enter_module_domain(ros_test_domain.A3_DOMAINS, r'^/ax/')


def tearDownModule():
    """시험 domain 예약을 반환합니다."""
    ros_test_domain.leave_module_domain(_DOMAIN_STATE)


class Counterparts(Node):
    """상대 소스 대신 사용하는 시험 생산자이며 실제 구동·승인 근거가 아닙니다."""

    def __init__(self, goal):
        super().__init__('operational_counterparts')
        self.goal, self.mode = goal, 'success'
        self.respond, self.assignment_valid = True, True
        self.position, self.publish_joints = 0.1, True
        self.child_goals, self.started = [], threading.Event()
        self.closing, self.callback_count = False, 0
        self.statuses = []
        self.sequence = 0
        self.revision = 1
        self.handoff_locked = False
        self.tasks = tasks_for(goal)
        self.task_pub = self.create_publisher(GroupTaskList, '/ax/fleet/tasks', STATE)
        self.joint_pub = self.create_publisher(JointState, '/ax/robot_1/joint_states', 10)
        self.stop_pub = self.create_publisher(ActuationState, '/ax/robot_1/safety/actuation_state', STATE)
        self.check_pub = self.create_publisher(
            AssignmentCheckResponse, '/ax/robot_1/executor/assignment_check/response', 50)
        self.create_subscription(AssignmentCheckRequest,
                                 '/ax/robot_1/executor/assignment_check/request', self.assignment, 50)
        self.create_subscription(RobotTaskStatus, '/ax/robot_1/executor/status',
                                 self.statuses.append, STATE)
        self.checker = self.create_client(CheckCommandLease, '/ax/robot_1/executor/lease/check_command',
                                          callback_group=ReentrantCallbackGroup())
        self.server = ActionServer(
            self, ProtectedArmTrajectory, '/ax/robot_1/arm/execute_trajectory',
            execute_callback=self.execute_arm, goal_callback=self.accept_arm,
            cancel_callback=lambda goal: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.create_timer(0.025, self.publish)

    def assignment(self, request):
        if self.respond:
            self.sequence += 1
            self.check_pub.publish(AssignmentCheckResponse(
                request_id=request.request_id, a_session_id=request.a_session_id,
                d_session_id='test-d4', assignment_generation=request.assignment_generation,
                sequence=self.sequence, valid=self.assignment_valid, validity_s=2.0))

    def publish(self):
        stamp = self.get_clock().now().nanoseconds
        stamp_meta(self.tasks.meta, stamp, revision=self.revision)
        self.task_pub.publish(self.tasks)
        if self.publish_joints:
            self.joint_pub.publish(JointState(
                header=Header(stamp=self.get_clock().now().to_msg()),
                name=['test_arm_joint'], position=[self.position], velocity=[0.0]))
        state = ActuationState(robot_id='robot_1', state=ActuationState.STOPPED,
                               block_reasons=['HANDOFF_LOCK'] if self.handoff_locked else [])
        stamp_meta(state.meta, stamp, schema=2)
        state.meta.source_id = 'a4_safety_gate'
        self.stop_pub.publish(state)

    def accept_arm(self, request):
        self.child_goals.append(deepcopy(request))
        if self.mode == 'late_accept':
            time.sleep(0.2)
        return GoalResponse.REJECT if self.mode == 'reject' else GoalResponse.ACCEPT

    def allowed(self, goal, phase):
        request = CheckCommandLease.Request(
            request_id=uuid4().hex, robot_id='robot_1', authority=2,
            execution_id=goal.execution_id, goal_id='', lease_generation=0,
            local_task_kind=ExecuteLocalTask.Goal.RETRACT_ARM, phase=phase,
            command_source=CheckCommandLease.Request.SOURCE_A4_ARM,
            command_id=goal.request_id, command_digest=hashlib.sha256(b'test-trajectory').hexdigest())
        future = self.checker.call_async(request)
        end = time.monotonic() + 1
        while not future.done() and time.monotonic() < end:
            time.sleep(0.005)
        return future.done() and future.result().allowed

    def execute_arm(self, handle):
        self.callback_count += 1
        try:
            return self._execute_arm(handle)
        finally:
            self.callback_count -= 1

    def _execute_arm(self, handle):
        result = ProtectedArmTrajectory.Result()
        if not self.allowed(handle.request, CheckCommandLease.Request.ACCEPT):
            handle.abort()
            result.status.outcome = ResultStatus.FAILED
            result.status.error_code = 'AUTHORITY_INVALID'
            return result
        self.started.set()
        end = time.monotonic() + 2.5
        while time.monotonic() < end:
            if self.closing:
                handle.abort()
                result.status.outcome = ResultStatus.FAILED
                return result
            if self.mode in ('success', 'false_success'):
                if self.mode == 'success':
                    self.position = 0.5
                handle.succeed()
                result.status.outcome = ResultStatus.SUCCEEDED
                return result
            if handle.is_cancel_requested and self.mode != 'ignore_cancel':
                handle.canceled()
                result.status.outcome = ResultStatus.CANCELED
                return result
            time.sleep(0.02)
        handle.abort()
        result.status.outcome = ResultStatus.FAILED
        return result

    def destroy_node(self):
        self.server.destroy()
        return super().destroy_node()


class OperationalRetractTests(unittest.TestCase):
    """허위 하위 성공과 취소 ACK를 실제 상태 확인으로 착각하지 않아야 합니다."""

    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.goal = retract_goal()
        rclpy.init(args=['--ros-args', '-p', 'robot_id:=robot_1', '-p', 'name_check_s:=0.0',
                         '-p', f'execution_db:={self.folder.name}/mock.db',
                         '-p', f'lease_db:={self.folder.name}/lease.db',
                         '-p', f'operational_db:={self.folder.name}/actual.db',
                         '-p', 'enable_retract_arm:=true', '-p', 'retraction_pose_approved:=true',
                         '-p', 'enable_pick_and_place:=true',
                         '-p', 'enable_handoff_checks:=true',
                         '-p', 'pick_and_place_timeout_s:=2.0',
                         '-p', 'retraction_joint_names:=[test_arm_joint]',
                         '-p', 'retraction_joint_positions:=[0.5]',
                         '-p', 'retraction_duration_s:=0.1', '-p', 'retraction_timeout_s:=3.0',
                         '-p', 'assignment_wait_s:=0.35', '-p', 'retraction_cancel_wait_s:=1.5',
                         '-p', 'use_sim_time:=false'])
        self.addCleanup(rclpy.try_shutdown)
        self.a3 = LocalTaskExecutor()
        self.a3.set_parameters([Parameter('use_sim_time', value=False)])
        self.addCleanup(lambda: self.a3.destroy_node())
        self.peer = Counterparts(self.goal)
        self.addCleanup(self.peer.destroy_node)
        self.client = ActionClient(self.peer, ExecuteLocalTask, '/ax/robot_1/executor/execute_local_task')
        self.addCleanup(self.client.destroy)
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(self.a3)
        self.executor.add_node(self.peer)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.addCleanup(self.stop)
        self.assertTrue(self.client.wait_for_server(timeout_sec=3))
        self.wait(lambda: self.a3.operational.inputs.matches(self.goal)
                  and self.a3.arm_retraction_evidence().reason == 'POSE_MISMATCH')

    def stop(self):
        # 시험 서버를 먼저 끝내 늦은 결과 Future까지 회수한 뒤 ROS 실행기를 닫는다.
        self.peer.closing = True
        end = time.monotonic() + 3
        while (self.peer.callback_count or self.a3.operational.pending_futures) and time.monotonic() < end:
            time.sleep(0.01)
        self.executor.shutdown(timeout_sec=5)
        self.thread.join(5)

    def wait(self, predicate, seconds=5):
        end = time.monotonic() + seconds
        while not predicate() and time.monotonic() < end:
            time.sleep(0.01)
        self.assertTrue(predicate())

    def send(self, request=None):
        future = self.client.send_goal_async(request or self.goal)
        self.wait(future.done)
        return future.result()

    def result(self, handle):
        future = handle.get_result_async()
        self.wait(future.done)
        return future.result().result

    def test_success_requires_real_joint_window_and_publishes_live_status(self):
        handle = self.send()
        self.assertTrue(handle.accepted)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.SUCCEEDED)
        self.wait(lambda: any(m.local_phase == 'SUCCEEDED' and m.meta.valid
                              for m in self.peer.statuses))
        # 상대 원본 검증기를 읽기 전용 호출하여 실제 상태의 실행 번호·구조도 확인한다.
        from ax_d4.common_contract import check_status
        from ax_d4.input_source import to_d4_status
        live = [m for m in self.peer.statuses if m.local_phase == 'SUCCEEDED'][-1]
        check_status(to_d4_status(live))
        self.assertEqual(len(self.peer.child_goals), 1)
        child = self.peer.child_goals[0]
        self.assertEqual((child.authority, child.goal_id, child.lease_generation), (2, '', 0))
        self.assertEqual(self.a3.ledger.accept_count(), 1)
        replay = self.send()
        self.assertEqual(self.result(replay).status.outcome, ResultStatus.SUCCEEDED)
        self.assertEqual(len(self.peer.child_goals), 1)

    def test_lower_action_success_without_joint_pose_is_not_success(self):
        self.peer.mode = 'false_success'
        result = self.result(self.send())
        self.assertNotEqual(result.status.outcome, ResultStatus.SUCCEEDED)

    def test_retract_waits_for_joint_sample_to_reach_ros_clock(self):
        original = self.a3.arm_retraction_evidence
        pending = [True]

        def evidence():
            if pending:
                pending.pop()
                return RetractionEvidence('UNKNOWN', 'JOINT_FEEDBACK_AWAITING_CLOCK')
            return original()

        self.a3.arm_retraction_evidence = evidence
        self.addCleanup(setattr, self.a3, 'arm_retraction_evidence', original)
        self.assertEqual(self.result(self.send()).status.outcome, ResultStatus.SUCCEEDED)

    def test_pick_and_stow_calls_c4_twice_and_requires_hold_evidence(self):
        self.check_manipulation(ExecuteLocalTask.Goal.PICK_AND_STOW, True, pending_transfer=True)

    def test_unload_calls_c4_with_cargo_as_the_pick_frame(self):
        self.check_manipulation(ExecuteLocalTask.Goal.UNLOAD_AND_PLACE, True)

    def test_c4_success_without_valid_hold_never_sends_place(self):
        self.check_manipulation(ExecuteLocalTask.Goal.PICK_AND_STOW, False)

    def handoff_request(self, operation, on_transporter=False, before_lock=False):
        goal = deepcopy(self.goal)
        goal.task_kind = getattr(ExecuteLocalTask.Goal, operation)
        ref = goal.execution
        ref.operation, ref.transfer_id = operation, 'xfer-' + str(uuid4())
        ref.execution_id = execution_id(ref, operation)
        goal.object_id = 'handoff-box'
        tasks = tasks_for(goal)
        task = tasks.tasks[0]
        task.object_id, task.transfer_id = goal.object_id, ref.transfer_id
        task.transfer_state = (GroupTaskStatus.TRANSFER_LOCKED
                               if on_transporter or operation == 'UNLOCK_HANDOFF'
                               else GroupTaskStatus.TRANSFER_UNKNOWN)
        if before_lock:
            task.transfer_state = GroupTaskStatus.TRANSFER_NONE
            task.transfer_id = ''
        if on_transporter:
            task.manipulator_robot_id, task.transporter_robot_id = 'robot_2', 'robot_1'
        self.peer.tasks = tasks
        self.peer.revision += 1
        self.wait(lambda: self.a3.operational.inputs.matches(goal, pending_transfer=before_lock))
        return goal

    def test_lock_requires_actual_a4_handoff_block(self):
        goal = self.handoff_request('LOCK_HANDOFF')
        handle = self.send(goal)
        self.assertTrue(handle.accepted)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.UNCERTAIN)
        self.assertFalse(self.peer.child_goals)

    def test_lock_confirmed_with_fresh_a4_stop_and_drive_block(self):
        self.peer.handoff_locked = True
        goal = self.handoff_request('LOCK_HANDOFF')
        handle = self.send(goal)
        self.assertTrue(handle.accepted)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.SUCCEEDED)
        self.assertFalse(self.peer.child_goals)

    def test_lock_waits_for_fleet_transfer_to_catch_up(self):
        self.peer.handoff_locked = True
        goal = self.handoff_request('LOCK_HANDOFF', before_lock=True)
        future = self.client.send_goal_async(goal)
        self.wait(lambda: bool(self.a3.operational.waiters))
        self.assertFalse(future.done())
        self.peer.tasks.tasks[0].transfer_state = GroupTaskStatus.TRANSFER_UNKNOWN
        self.peer.tasks.tasks[0].transfer_id = goal.execution.transfer_id
        self.peer.revision += 1
        self.wait(future.done)
        handle = future.result()
        self.assertTrue(handle.accepted)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.SUCCEEDED)

    def test_confirm_load_accepts_only_observed_cargo(self):
        self.peer.handoff_locked = True
        goal = self.handoff_request('CONFIRM_LOAD', on_transporter=True)
        publisher = self.peer.create_publisher(LoadState, '/ax/robot_1/load/state', STATE)
        self.wait(lambda: publisher.get_subscription_count() > 0)
        handle = self.send(goal)
        self.assertTrue(handle.accepted)
        message = LoadState(robot_id='robot_1', object_id=goal.object_id,
                            state=LoadState.STOWED, source=LoadState.SOURCE_GROUND_TRUTH,
                            in_zone=True)

        def publish_load():
            stamp_meta(message.meta, self.peer.get_clock().now().nanoseconds)
            publisher.publish(message)

        timer = self.peer.create_timer(0.025, publish_load)
        self.addCleanup(timer.cancel)
        result = self.result(handle)
        self.assertEqual((result.status.outcome, result.load_state),
                         (ResultStatus.SUCCEEDED, LoadState.STOWED))
        unlock = deepcopy(goal)
        unlock.task_kind, unlock.execution.operation = ExecuteLocalTask.Goal.UNLOCK_HANDOFF, 'UNLOCK_HANDOFF'
        unlock.execution.execution_id = execution_id(unlock.execution, unlock.execution.operation)
        unlocked = self.send(unlock)
        self.assertTrue(unlocked.accepted)
        self.assertEqual(self.result(unlocked).status.outcome, ResultStatus.SUCCEEDED)

    def test_unlock_manipulator_requires_released_tool_and_retracted_arm(self):
        self.peer.handoff_locked = True
        self.peer.position = 0.5
        goal = self.handoff_request('UNLOCK_HANDOFF')
        self.peer.tasks.tasks[0].transfer_state = GroupTaskStatus.TRANSFER_LOCKED
        self.peer.revision += 1
        self.wait(lambda: self.a3.arm_retraction_evidence().state == 'RETRACTED'
                  and self.a3.operational.inputs.matches(goal))
        publisher = self.peer.create_publisher(ToolHoldState,
                                               '/ax/robot_1/manipulation/hold_state', STATE)
        handle = self.send(goal)
        self.assertTrue(handle.accepted)
        message = ToolHoldState(robot_id='robot_1', object_id=goal.object_id,
                                state=ToolHoldState.RELEASED, evidence='TEST_RELEASE')

        def publish_hold():
            stamp_meta(message.meta, self.peer.get_clock().now().nanoseconds)
            message.meta.source_id = 'c4_manipulate_object_server'
            publisher.publish(message)

        timer = self.peer.create_timer(0.025, publish_hold)
        self.addCleanup(timer.cancel)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.SUCCEEDED)

    def check_manipulation(self, kind, publish_valid, pending_transfer=False):
        goal = deepcopy(self.goal)
        goal.task_kind = kind
        ref = goal.execution
        stowing = kind == ExecuteLocalTask.Goal.PICK_AND_STOW
        ref.operation = 'PICK_AND_STOW' if stowing else 'UNLOAD_AND_PLACE'
        ref.transfer_id = 'xfer-' + str(uuid4())
        ref.execution_id = execution_id(ref, ref.operation)
        goal.object_id = 'box-1'
        goal.source_location_id, goal.destination_location_id = 'station_src', 'station_dst'
        goal.inventory_revision = goal.source_location_revision = goal.destination_location_revision = 1
        frames = ('map', 'robot_2/cargo_link') if stowing else ('robot_2/cargo_link', 'map')
        goal.pick_pose.header.frame_id, goal.place_pose.header.frame_id = frames
        goal.pick_pose.pose.orientation.w = goal.place_pose.pose.orientation.w = 1.
        goal.budgets = [BudgetGrant(budget_grant_id='budget-' + operation.lower(),
                                    kind='GRASP_ATTEMPT', granted_attempts=1, time_budget_s=3.,
                                    allowed_execution_ids=[execution_id(ref, operation)])
                        for operation in ('PICK', 'PLACE')]
        tasks = tasks_for(goal)
        tasks.tasks[0].transfer_id = ref.transfer_id
        tasks.tasks[0].object_id = goal.object_id
        tasks.tasks[0].transfer_state = (GroupTaskStatus.TRANSFER_UNKNOWN if pending_transfer
                                         else GroupTaskStatus.TRANSFER_LOCKED)
        self.peer.tasks = tasks
        self.peer.revision += 1
        observed = []
        publisher = self.peer.create_publisher(ToolHoldState,
                                               '/ax/robot_1/manipulation/hold_state', STATE)
        lease_root = '/ax/robot_1/manipulation/lease'
        lease_requests = self.peer.create_publisher(ExecutionLeaseRequest, lease_root + '/request', 50)
        grants = {}
        self.peer.create_subscription(ExecutionLeaseGrant, lease_root + '/grant',
                                      lambda event: grants.update({event.request_id: event}), 50)

        def execute_c4(handle):
            request = handle.request
            lease_id = uuid4().hex
            lease_requests.publish(ExecutionLeaseRequest(
                request_id=lease_id, kind=ExecutionLeaseRequest.FIRST,
                goal_id=bytes(handle.goal_id.uuid).hex(), c_session_id='test-c4',
                execution_id=request.execution.execution_id,
                budget_grant_id=request.budgets[0].budget_grant_id))
            deadline = time.monotonic() + 0.5
            while lease_id not in grants and time.monotonic() < deadline:
                time.sleep(0.005)
            if lease_id not in grants or not grants[lease_id].granted:
                handle.abort()
                return ManipulateObject.Result(status=ResultStatus(outcome=ResultStatus.FAILED))
            observed.append((request.execution.operation, request.execution.execution_id,
                             request.target_pose.header.frame_id))
            state = (ToolHoldState.HELD if request.operation == ManipulateObject.Goal.PICK
                     else ToolHoldState.RELEASED)
            message = ToolHoldState(robot_id='robot_1', object_id=request.object_id,
                                    state=state, evidence='TEST_ATTACH_TRANSITION')
            stamp_meta(message.meta, self.peer.get_clock().now().nanoseconds,
                       revision=len(observed))
            message.meta.source_id = 'c4_manipulate_object_server'
            message.meta.valid = publish_valid
            publisher.publish(message)
            handle.succeed()
            return ManipulateObject.Result(status=ResultStatus(outcome=ResultStatus.SUCCEEDED),
                                           object_hold_state=state, attempt_count=1,
                                           usage=[AttemptUsage(
                                               budget_grant_id=request.budgets[0].budget_grant_id,
                                               execution_id=request.execution.execution_id,
                                               kind='GRASP_ATTEMPT', state=AttemptUsage.FINISHED)])

        server = ActionServer(self.peer, ManipulateObject, '/ax/robot_1/manipulation/execute',
                              execute_callback=execute_c4, callback_group=ReentrantCallbackGroup())
        self.addCleanup(server.destroy)
        self.wait(lambda: self.a3.operational.inputs.matches(goal, pending_transfer=pending_transfer)
                  and self.a3.operational.manipulation.server_is_ready()
                  and lease_requests.get_subscription_count() > 0
                  and publisher.get_subscription_count() > 0)
        fields = message_to_ordereddict(goal)
        execution = fields.pop('execution')
        inputs = {key: fields.pop(key) for key in ('pick_pose', 'place_pose', 'budgets')}
        events = []
        port = A3ActionPort(self.peer, ['robot_1'], {ref.execution_id: inputs},
                            lambda _, event: events.append(event))
        self.addCleanup(port.close)
        intent = CommandIntent('LOCAL_TASK', ref.task_id, ref.step_key, ref.operation,
                               'robot_1', goal.peer_robot_id, execution, fields, '')
        self.wait(port.clients['robot_1'].server_is_ready)
        reserved_uuid = str(uuid4())
        port.dispatch(intent, reserved_uuid)
        if pending_transfer:
            self.wait(lambda: bool(self.a3.operational.waiters))
            self.assertFalse(events)
            self.peer.tasks.tasks[0].transfer_state = GroupTaskStatus.TRANSFER_LOCKED
            self.peer.revision += 1
        self.wait(lambda: any(isinstance(event, StepResult) for event in events))
        self.assertEqual(events[0], D2GoalResponse(reserved_uuid, True, 'LIVE'))
        self.assertEqual(events[-1].goal_uuid, reserved_uuid)
        self.assertEqual(events[-1].outcome,
                         ResultStatus.SUCCEEDED if publish_valid else ResultStatus.UNCERTAIN)
        replay = self.send(goal)
        self.assertTrue(replay.accepted)
        self.assertEqual(self.result(replay).status.outcome,
                         ResultStatus.SUCCEEDED if publish_valid else ResultStatus.UNCERTAIN)
        operations = ('PICK', 'PLACE') if publish_valid else ('PICK',)
        self.assertEqual(observed, [(operation, execution_id(ref, operation), frame)
                                    for operation, frame in zip(operations, frames)])

    def test_missing_d4_confirmation_sends_no_arm_goal(self):
        self.peer.respond = False
        result = self.result(self.send())
        self.assertEqual(result.status.error_code, 'ASSIGNMENT_STALE')
        self.assertFalse(self.peer.child_goals)

    def test_cancel_needs_lower_terminal_and_fresh_actual_stop(self):
        self.peer.mode = 'hold'
        handle = self.send()
        self.wait(self.peer.started.is_set)
        cancellation = handle.cancel_goal_async()
        self.wait(cancellation.done)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.CANCELED)
        self.assertIsNone(self.a3.authority.context)

    def test_cancel_ack_without_lower_terminal_is_uncertain_and_blocks_next(self):
        self.peer.mode = 'ignore_cancel'
        handle = self.send()
        self.wait(self.peer.started.is_set)
        future = handle.cancel_goal_async()
        self.wait(future.done)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.UNCERTAIN)
        self.assertTrue(self.a3.operational.store.blocked())
        another = retract_goal()
        self.peer.tasks = tasks_for(another)
        self.peer.revision += 1
        self.wait(lambda: self.a3.operational.inputs.matches(another))
        self.assertFalse(self.send(another).accepted)

    def test_duplicate_inflight_goal_does_not_send_second_command(self):
        self.peer.mode = 'hold'
        original = self.send()
        self.wait(self.peer.started.is_set)
        duplicate = self.send()
        self.assertTrue(duplicate.accepted)
        future = duplicate.cancel_goal_async()
        self.wait(future.done)
        self.assertFalse(future.result().goals_canceling)
        self.peer.mode = 'success'
        self.assertEqual(self.result(original).status.outcome, ResultStatus.SUCCEEDED)
        self.assertEqual(self.result(duplicate).status.outcome, ResultStatus.SUCCEEDED)
        self.assertEqual(len(self.peer.child_goals), 1)

    def test_other_arguments_same_id_and_held_task_are_rejected(self):
        altered = deepcopy(self.goal)
        altered.execution.execution_id = 'invalid-id'
        self.assertFalse(self.send(altered).accepted)
        self.peer.tasks.tasks[0].hold_ids = ['hold-test']
        self.peer.revision += 1
        self.wait(lambda: not self.a3.operational.inputs.matches(self.goal))
        self.assertFalse(self.send().accepted)
        self.assertFalse(self.peer.child_goals)

    def test_rejected_a4_goal_is_recorded_without_retry(self):
        self.peer.mode = 'reject'
        result = self.result(self.send())
        self.assertEqual(result.status.outcome, ResultStatus.FAILED)
        self.assertEqual(len(self.peer.child_goals), 1)

    def test_profile_cannot_change_after_start_and_missing_approval_blocks(self):
        results = self.a3.set_parameters([Parameter('enable_retract_arm', value=False)])
        self.assertFalse(results[0].successful)
        self.assertTrue(self.a3.get_parameter('enable_retract_arm').value)
        # 시험에서 승인 근거 상실을 주입한다. 운영에서는 승인 프로필을 재시작 인자로만 받는다.
        self.a3.arm_retraction.approved = False
        self.assertFalse(self.send().accepted)
        self.assertFalse(self.peer.child_goals)

    def test_assignment_revocation_cancels_active_operation(self):
        self.peer.mode = 'hold'
        handle = self.send()
        self.wait(self.peer.started.is_set)
        self.peer.assignment_valid = False
        result = self.result(handle)
        self.assertEqual(result.status.outcome, ResultStatus.FAILED)
        self.assertEqual(result.status.error_code, 'ASSIGNMENT_STALE')
        self.assertIsNone(self.a3.authority.context)

    def test_late_child_accept_after_parent_cancel_never_gets_command_authority(self):
        self.peer.mode = 'late_accept'
        handle = self.send()
        self.wait(lambda: bool(self.peer.child_goals))
        future = handle.cancel_goal_async()
        self.wait(future.done)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.CANCELED)
        self.assertEqual(self.a3.ledger.accept_count(), 0)

    def test_restart_replays_uncertain_without_resending_saved_child(self):
        data, digest = checked_request(self.goal)
        store = self.a3.operational.store
        store.reserve(self.goal.execution.execution_id, digest, data)
        store.checkpoint(self.goal.execution.execution_id, 'RETRACTING', 'f' * 32)
        # 프로세스 재시작처럼 콜백 스레드를 먼저 끝낸다. 실행 중 노드 파괴를 섞지 않는다.
        self.executor.shutdown(timeout_sec=5)
        self.thread.join(5)
        self.a3.destroy_node()
        self.a3 = LocalTaskExecutor()
        self.a3.set_parameters([Parameter('use_sim_time', value=False)])
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(self.a3)
        self.executor.add_node(self.peer)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.wait(lambda: self.a3.operational.inputs.matches(self.goal))
        self.assertTrue(self.a3.operational.store.blocked())
        result = self.result(self.send())
        self.assertEqual(result.status.outcome, ResultStatus.UNCERTAIN)
        self.assertFalse(self.peer.child_goals)

    def test_checkpoint_failure_blocks_wire_command_and_returns_uncertain(self):
        # 전송 의도를 기록할 수 없으면 하위 서버가 준비됐어도 명령을 내보내지 않는다.
        def fail_checkpoint(*args, **kwargs):
            raise sqlite3.OperationalError('injected storage failure')

        self.a3.operational.store.checkpoint = fail_checkpoint
        result = self.result(self.send())
        self.assertEqual(result.status.outcome, ResultStatus.UNCERTAIN)
        self.assertTrue(self.a3.operational.store.blocked())
        self.assertFalse(self.peer.child_goals)

    def test_cancel_status_failure_does_not_prevent_lower_cancel(self):
        self.peer.mode = 'hold'
        handle = self.send()
        self.wait(self.peer.started.is_set)
        original = self.a3.operational.phase

        def broken_status(execution, phase, *args, **kwargs):
            if phase == 'CANCELING':
                raise RuntimeError('injected feedback failure')
            return original(execution, phase, *args, **kwargs)

        self.a3.operational.phase = broken_status
        future = handle.cancel_goal_async()
        self.wait(future.done)
        self.assertEqual(self.result(handle).status.outcome, ResultStatus.CANCELED)
        self.assertTrue(self.a3.operational.failed)
