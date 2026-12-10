"""A3 실제 실행 기반과 승인된 팔 후퇴를 연결합니다. 기본값으로 실제 구동을 열지 않습니다."""

from copy import deepcopy
import hashlib
import json
import math
import re
import sqlite3
import threading
import time
from uuid import UUID as ParsedUUID, uuid4

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from ax_interfaces.action import ExecuteLocalTask, ManipulateObject, ProtectedArmTrajectory
from ax_interfaces.msg import ActuationState, AttemptUsage, ExecutionRef, GroupTaskList
from ax_interfaces.msg import LoadState, ResultStatus
from ax_interfaces.msg import RobotTaskStatus, ToolHoldState
from ax_task_executor.mock_executor import goal_key_of
from ax_task_executor.operational_inputs import OperationalInputs
from ax_task_executor.operational_store import OperationalStore
from ax_task_executor.runtime_authority import RuntimeAuthority
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient, CancelResponse, GoalResponse
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from trajectory_msgs.msg import JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID


def task_result(outcome, code='', detail=''):
    """물리 상태가 불명확할 때 성공·취소 완료로 바꾸지 않는 공통 결과를 만듭니다."""
    result = ExecuteLocalTask.Result()
    result.status = ResultStatus(outcome=outcome, error_code=code, detail=detail)
    return result


MANIPULATION = {
    ExecuteLocalTask.Goal.PICK_AND_STOW: 'PICK_AND_STOW',
    ExecuteLocalTask.Goal.UNLOAD_AND_PLACE: 'UNLOAD_AND_PLACE',
}
HANDOFF_CHECKS = {
    ExecuteLocalTask.Goal.LOCK_HANDOFF: 'LOCK_HANDOFF',
    ExecuteLocalTask.Goal.UNLOCK_HANDOFF: 'UNLOCK_HANDOFF',
    ExecuteLocalTask.Goal.CONFIRM_LOAD: 'CONFIRM_LOAD',
}
OPERATIONS = {**MANIPULATION, **HANDOFF_CHECKS, ExecuteLocalTask.Goal.RETRACT_ARM: 'RETRACT_ARM'}
OPERATIONAL_KINDS = frozenset(OPERATIONS)


def execution_id(ref, operation):
    data = {'root_execution_id': ref.root_execution_id, 'step_key': ref.step_key,
            'operation': operation, 'attempt_index': ref.attempt_index}
    return hashlib.sha256(json.dumps(
        data, ensure_ascii=False, sort_keys=True, separators=(',', ':')).encode()).hexdigest()[:32]


def checked_request(request):
    """D-03 실행 번호와 실제 작업 요청의 구조를 검사합니다."""
    ref = request.execution
    operation = OPERATIONS.get(request.task_kind)
    if (request.task_kind not in OPERATIONAL_KINDS or ref.operation != operation
            or ref.derive_rule_version != 'derive-v1' or ref.attempt_index != 0
            or not re.fullmatch(r'team_[0-9]+', ref.team_id)
            or not ref.step_key or ref.task_revision <= 0
            or ref.assignment_generation <= 0 or request.map_revision <= 0):
        raise ValueError('invalid operational request')
    if request.task_kind in MANIPULATION:
        cargo_frame = request.peer_robot_id + '/cargo_link'
        frames = ('map', cargo_frame) if operation == 'PICK_AND_STOW' else (cargo_frame, 'map')
        if (not ref.transfer_id or not re.fullmatch(r'robot_[1-4]', request.peer_robot_id)
                or not request.object_id or request.inventory_revision <= 0
                or not request.source_location_id or request.source_location_revision <= 0
                or not request.destination_location_id
                or request.destination_location_revision <= 0):
            raise ValueError('transfer request requires peer, object and location revisions')
        for pose, frame in zip((request.pick_pose, request.place_pose), frames):
            p, q = pose.pose.position, pose.pose.orientation
            if (pose.header.frame_id != frame
                    or not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                    or not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1., abs_tol=1e-5)):
                raise ValueError('invalid manipulation target pose')
        grants = [budget.budget_grant_id for budget in request.budgets]
        if len(set(grants)) != len(grants):
            raise ValueError('duplicate delegated budget IDs')
        for child in ('PICK', 'PLACE'):
            child_id = execution_id(ref, child)
            if not any(budget.kind == 'GRASP_ATTEMPT' and budget.granted_attempts > 0
                       and budget.budget_grant_id and child_id in budget.allowed_execution_ids
                       and math.isfinite(budget.time_budget_s) and budget.time_budget_s > 0
                       for budget in request.budgets):
                raise ValueError(f'missing delegated budget for {child}')
    else:
        if request.pick_pose != PoseStamped() or request.place_pose != PoseStamped():
            raise ValueError('non-manipulation actions do not take target poses')
        if (request.task_kind in HANDOFF_CHECKS and
                (not ref.transfer_id or not request.peer_robot_id
                 or not request.object_id)):
            raise ValueError('handoff observation requires a transfer, peer and object')
    for name, prefix in (('task_id', 'task-'), ('assignment_id', 'asg-'),
                         ('root_execution_id', 'exec-')):
        value = getattr(ref, name)
        parsed = ParsedUUID(value[len(prefix):]) if value.startswith(prefix) else None
        if parsed is None or parsed.version != 4 or str(parsed) != value[len(prefix):]:
            raise ValueError('invalid execution identity')
    if ref.execution_id != execution_id(ref, operation):
        raise ValueError('execution_id does not match derive-v1')
    data = message_to_ordereddict(request)
    fingerprint_data = deepcopy(data)
    # 같은 실행의 재조회는 task_revision만 달라도 기존 결과로 연결한다.
    fingerprint_data['execution'].pop('task_revision')
    return data, json.dumps(fingerprint_data, sort_keys=True, separators=(',', ':'))


class OperationalRetract:
    """실제 작업과 모의 CONFIRM_LOAD의 결과 계산과 원장을 분리합니다."""

    def __init__(self, node):
        """승인 자세·작업 문맥·배정·하위 서버가 준비돼야 실제 전송을 허용합니다."""
        self.node = node
        self.lock = threading.RLock()
        self.closed = self.failed = False
        self.waiters = set()
        self.pending_futures = set()
        self.running = {}
        self.cancelled = set()
        self.revision, self.session = 0, uuid4().hex
        self.source = f'a3_local_task_executor_{node.robot_id}'

        def parameter(name, value):
            return node.declare_parameter(
                name, value, descriptor=ParameterDescriptor(read_only=True)).value

        # 실행 중 설정 표시와 실제 승인 자세가 달라지지 않도록 시작 인자로만 받는다.
        self.enabled = parameter('enable_retract_arm', False)
        self.manipulation_enabled = parameter('enable_pick_and_place', False)
        self.handoff_enabled = parameter('enable_handoff_checks', False)
        self.duration = float(parameter('retraction_duration_s', 2.0))
        self.timeout = float(parameter('retraction_timeout_s', 15.0))
        self.manipulation_timeout = float(parameter('pick_and_place_timeout_s', 45.0))
        self.assignment_wait = float(parameter('assignment_wait_s', 2.0))
        self.cancel_wait = float(parameter('retraction_cancel_wait_s', 3.0))
        if (not all(math.isfinite(v) and v > 0 for v in
                    (self.duration, self.timeout, self.manipulation_timeout,
                     self.assignment_wait, self.cancel_wait))
                or self.timeout < self.duration + 0.5 or self.timeout > 120
                or self.manipulation_timeout > 120
                or self.cancel_wait > 30 or self.assignment_wait > 10):
            raise ValueError('invalid operational retraction timing')
        path = parameter('operational_db', '')
        path = path or node.get_parameter('execution_db').value + '.operational.sqlite3'
        interrupted = message_to_ordereddict(task_result(
            ResultStatus.UNCERTAIN, detail='재시작 전 실제 작업의 완료를 확인하지 못했습니다. 재전송하지 않습니다.'))
        self.store = OperationalStore(path, node.robot_id, interrupted)
        self.inputs = OperationalInputs(node.robot_id, lambda: node.get_clock().now().nanoseconds)
        self.client = self.cancel_client = self.manipulation = self.manipulation_cancel = None
        self.wait_timer = None
        if self.enabled:
            base = f'/ax/{node.robot_id}/arm/execute_trajectory'
            self.client = ActionClient(node, ProtectedArmTrajectory, base,
                                       callback_group=node.action_group)
            self.cancel_client = node.create_client(
                CancelGoal, base + '/_action/cancel_goal', callback_group=node.action_group)
        if self.manipulation_enabled:
            base = f'/ax/{node.robot_id}/manipulation/execute'
            self.manipulation = ActionClient(node, ManipulateObject, base,
                                             callback_group=node.action_group)
            self.manipulation_cancel = node.create_client(
                CancelGoal, base + '/_action/cancel_goal', callback_group=node.action_group)
        if self.enabled or self.manipulation_enabled or self.handoff_enabled:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(GroupTaskList, '/ax/fleet/tasks', self.inputs.on_tasks, qos)
            node.create_subscription(ActuationState, f'/ax/{node.robot_id}/safety/actuation_state',
                                     self.inputs.on_stop, qos)
            if self.manipulation_enabled or self.handoff_enabled:
                node.create_subscription(
                    ToolHoldState,
                    f'/ax/{node.robot_id}/manipulation/hold_state',
                    self.inputs.on_hold, qos)
            if self.handoff_enabled:
                node.create_subscription(LoadState, f'/ax/{node.robot_id}/load/state',
                                         self.inputs.on_load, qos)
            # 매 대기마다 타이머를 파괴하면 다른 실행기 스레드의 준비된 콜백과 경합한다.
            # 노드 수명 동안 하나를 재사용하고 기다리는 Future만 깨운다.
            self.wait_timer = node.create_timer(
                0.025, self.wake_waiters, clock=node.status_clock,
                callback_group=node.action_group)
        recovered = self.store.recovery()
        if recovered:
            execution = ExecutionRef()
            set_message_fields(execution, recovered['request']['execution'])
            result = ExecuteLocalTask.Result()
            set_message_fields(result, recovered['result'])
            self.phase(execution, 'UNCERTAIN', result=result, persist=False)

    async def accept(self, request):
        """실제 요청을 먼저 영속화하고 동일 실행 ID의 인자 변경·모의 원장 충돌을 거절합니다."""
        claimed = False
        try:
            data, fingerprint = checked_request(request)
            existing = self.store.lookup(request.execution.execution_id)
            replay = existing is not None and existing['result'] is not None
            if existing and existing['fingerprint'] != fingerprint:
                return GoalResponse.REJECT
            if request.task_kind in HANDOFF_CHECKS:
                enabled = self.handoff_enabled
            elif request.task_kind in MANIPULATION:
                enabled = self.manipulation_enabled
            else:
                enabled = self.enabled and self.node.arm_retraction.approved
            if not replay and (not enabled or self.closed or self.failed
                               or self.store.blocked()
                               or not isinstance(self.node.authority, RuntimeAuthority)):
                return GoalResponse.REJECT
            if not replay and request.task_kind != ExecuteLocalTask.Goal.RETRACT_ARM:
                # Action과 FleetTasks의 도착 순서는 다를 수 있다. 새 인계가 확인되기 전에는 수락하지 않는다.
                deadline = time.monotonic() + self.assignment_wait
                while (not self.closed and not self.failed and time.monotonic() < deadline
                       and not self.inputs.matches(request)
                       and self.inputs.matches(request, pending_transfer=True)):
                    await self.pause()
            if not replay and (self.closed or self.failed or not self.inputs.matches(request)):
                self.node.get_logger().warn(
                    'Operational goal rejected: no matching fleet state for '
                    f'{request.execution.step_key}')
                return GoalResponse.REJECT
            if self.node.store.contains(request.execution.execution_id):
                return GoalResponse.REJECT
            busy, claimed = self.node.state.claim(request.execution.execution_id, replay)
            if busy and not replay:
                return GoalResponse.REJECT
            if not self.store.reserve(request.execution.execution_id, fingerprint, data):
                raise ValueError('execution arguments or recovery state changed')
            return GoalResponse.ACCEPT
        except (ValueError, sqlite3.Error) as error:
            if isinstance(error, sqlite3.Error):
                self.failed = True
                self.invalidate()
            self.node.get_logger().error(f'Operational goal rejected: {error!r}')
            if claimed:
                self.node.state.release(request.execution.execution_id)
            return GoalResponse.REJECT

    def cancel(self, handle):
        """원래 실제 Goal의 취소만 받아들이며 결과 조회 Goal은 원래 작업을 취소하지 못합니다."""
        with self.lock:
            value = self.running.get(handle.request.execution.execution_id)
            if value is None or value[0] != goal_key_of(handle):
                return CancelResponse.REJECT
            self.cancelled.add(goal_key_of(handle))
            return CancelResponse.ACCEPT

    def admitted(self, handle):
        """수락된 첫 Goal을 실행 전에 정해 초기 취소와 재조회 취소를 구별합니다."""
        execution_id = handle.request.execution.execution_id
        try:
            row = self.store.lookup(execution_id)
            if row is not None and row['result'] is not None:
                return
        except sqlite3.Error:
            # 수락 이후 원장이 고장 나도 콜백을 종료시키지 않는다. 실행 경로가 미확정으로 끝낸다.
            self.failed = True
        with self.lock:
            self.running.setdefault(execution_id, (goal_key_of(handle), Future()))

    def cancel_requested(self, handle):
        """ROS 취소 상태 전이가 완료되기 전에도 이미 수락한 취소 표시를 확인합니다."""
        with self.lock:
            return handle.is_cancel_requested or goal_key_of(handle) in self.cancelled

    async def pause(self):
        """대기 중 실행기 스레드를 점유하지 않아 lease·배정·센서 콜백이 계속 동작합니다."""
        wake = Future()
        with self.lock:
            if self.closed:
                return
            self.waiters.add(wake)

        try:
            await wake
        finally:
            with self.lock:
                self.waiters.discard(wake)

    def wake_waiters(self):
        """재사용하는 단조 시계 타이머가 현재 대기만 깨우며 잠금 밖에서 완료를 알립니다."""
        with self.lock:
            waiters = tuple(self.waiters)
            self.waiters.clear()
        for wake in waiters:
            if not wake.done():
                wake.set_result(True)

    def phase(self, execution, phase, handle=None, result=None, persist=True):
        """원장 단계·상태 토픽·Feedback이 같은 문자열을 사용하게 합니다."""
        if persist:
            self.store.checkpoint(execution.execution_id, phase)
        message = RobotTaskStatus(robot_id=self.node.robot_id, execution=deepcopy(execution),
                                  local_phase=phase)
        self.revision += 1
        message.meta.schema_version = 1
        message.meta.source_id, message.meta.source_session_id = self.source, self.session
        message.meta.revision = self.revision
        message.meta.valid = not self.failed
        if result is not None:
            message.last_result = deepcopy(result.status)
        with self.node._status_lock:
            self.node.task_status = message
        self.node.publish_task_status()
        if handle is not None:
            handle.publish_feedback(ExecuteLocalTask.Feedback(phase=phase, progress=0.5))

    def authority_valid(self, execution):
        """배정 만료를 먼저 반영하고 활성 로컬 작업 권한이 아직 같은지 검사합니다."""
        authority = self.node.authority
        authority.expire_assignment()
        with authority.lock:
            ctx = authority.context
            return (ctx is not None and not ctx.revoked
                    and ctx.execution_id == execution.execution_id
                    and ctx.local_task_kind == ExecuteLocalTask.Goal.RETRACT_ARM
                    and authority.assignment == (execution.assignment_id,
                                                 execution.assignment_generation))

    def invalidate(self):
        """개발 정책으로 결과를 조회하는 경우에도 예외 없이 실제 권한만 무효화합니다."""
        if isinstance(self.node.authority, RuntimeAuthority):
            self.node.authority.invalidate_assignment()

    def reply(self, handle, data):
        """저장한 결과만 반환합니다. 재조회는 상태 발행이나 물리 전송을 반복하지 않습니다."""
        result = ExecuteLocalTask.Result()
        set_message_fields(result, deepcopy(data))
        if result.status.outcome == ResultStatus.SUCCEEDED:
            handle.succeed()
        elif result.status.outcome == ResultStatus.CANCELED and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return result

    async def execute(self, handle):
        """재요청은 기존 완료를 기다리고, 실제 실행은 실행 ID당 한 Goal만 담당합니다."""
        execution = handle.request.execution
        done, owner = None, False
        send = None
        result_future = None
        child_uuid = ''
        try:
            row = self.store.lookup(execution.execution_id)
            if row['result'] is not None:
                return self.reply(handle, row['result'])
            with self.lock:
                primary, done = self.running[execution.execution_id]
            if primary != goal_key_of(handle):
                await done
                return self.reply(handle, self.store.lookup(execution.execution_id)['result'])
            owner = True
            self.node.state.begin(execution.execution_id, goal_key_of(handle), done)
            self.phase(execution, 'VALIDATING', handle)
            if self.cancel_requested(handle):
                return self.finish(handle, task_result(ResultStatus.CANCELED))
            self.node.start_task_authority(execution)
            end = time.monotonic() + self.assignment_wait
            while time.monotonic() < end:
                if self.cancel_requested(handle):
                    return self.finish(handle, task_result(ResultStatus.CANCELED))
                with self.node.authority.lock:
                    confirmed = self.node.authority.assignment == (
                        execution.assignment_id, execution.assignment_generation)
                if confirmed:
                    break
                await self.pause()
            else:
                return self.finish(handle, task_result(ResultStatus.FAILED, 'ASSIGNMENT_STALE'))
            if handle.request.task_kind in MANIPULATION:
                return self.finish(handle, await self.execute_manipulation(handle))
            if handle.request.task_kind in HANDOFF_CHECKS:
                return self.finish(handle, await self.confirm_handoff(handle))
            evidence = self.node.arm_retraction_evidence()
            while (evidence.reason == 'JOINT_FEEDBACK_AWAITING_CLOCK'
                   and not self.closed and not self.failed and time.monotonic() < end):
                if self.cancel_requested(handle):
                    return self.finish(handle, task_result(ResultStatus.CANCELED))
                await self.pause()
                evidence = self.node.arm_retraction_evidence()
            fresh = evidence.reason in (
                'CONFIRMED', 'POSE_MISMATCH', 'ARM_MOVING', 'STOP_WINDOW_INCOMPLETE')
            if (self.closed or self.failed or not fresh or not self.inputs.matches(handle.request)
                    or not self.client.server_is_ready()):
                return self.finish(handle, task_result(
                    ResultStatus.FAILED, 'AUTHORITY_INVALID', '현재 관절·작업 목록·A4 서버를 확인하지 못했습니다.'))
            self.node.authority.activate_goal(
                execution, local_task_kind=ExecuteLocalTask.Goal.RETRACT_ARM)
            goal = ProtectedArmTrajectory.Goal(
                request_id='retract-' + uuid4().hex,
                authority=ProtectedArmTrajectory.Goal.AUTH_A3_LOCAL_TASK,
                execution_id=execution.execution_id, goal_id='', lease_generation=0)
            goal.trajectory.joint_names = list(self.node.arm_retraction.names)
            point = JointTrajectoryPoint(positions=list(self.node.arm_retraction.positions),
                                         velocities=[0.0] * len(self.node.arm_retraction.names))
            point.time_from_start.sec = int(self.duration)
            point.time_from_start.nanosec = int((self.duration % 1) * 1_000_000_000)
            goal.trajectory.points = [point]
            child_uuid = uuid4().hex
            # 전송이 실제로 일어나기 전에 의도와 정확한 하위 UUID를 FULL 커밋한다.
            self.store.checkpoint(execution.execution_id, 'RETRACTING', child_uuid)
            self.node.arm_retraction.restart_window()
            send = self.track(self.client.send_goal_async(
                goal, goal_uuid=UUID(uuid=list(bytes.fromhex(child_uuid)))))
            self.phase(execution, 'RETRACTING', handle, persist=False)
            end = time.monotonic() + self.timeout
            confirming = False
            while not self.closed:
                outcome, code = None, ''
                if self.cancel_requested(handle):
                    outcome = ResultStatus.CANCELED
                elif (not self.authority_valid(execution)
                      or not self.inputs.matches(handle.request)):
                    outcome, code = ResultStatus.FAILED, 'ASSIGNMENT_STALE'
                elif time.monotonic() >= end:
                    outcome = ResultStatus.TIMED_OUT
                if outcome is not None:
                    result = await self.cancel_child(
                        handle, send, child_uuid, outcome, code, result_future)
                    return self.finish(handle, result)
                if send.done() and result_future is None:
                    child = send.result()
                    if not child.accepted:
                        return self.finish(handle, task_result(
                            ResultStatus.FAILED, 'AUTHORITY_INVALID'))
                    result_future = self.track(child.get_result_async())
                if result_future is not None and result_future.done():
                    response = result_future.result()
                    if (response.status != GoalStatus.STATUS_SUCCEEDED
                            or response.result.status.outcome != ResultStatus.SUCCEEDED):
                        result = await self.cancel_child(
                            handle, send, child_uuid, ResultStatus.FAILED,
                            response.result.status.error_code, result_future)
                        return self.finish(handle, result)
                    if not confirming:
                        self.phase(execution, 'CONFIRMING_RETRACT', handle)
                        confirming = True
                    if self.node.arm_retraction_evidence().state == 'RETRACTED':
                        return self.finish(handle, task_result(ResultStatus.SUCCEEDED))
                await self.pause()
            raise RuntimeError('executor closed during real task')
        except Exception as error:
            self.node.get_logger().error(f'Operational task uncertain: {error!r}')
            self.invalidate()
            result = task_result(ResultStatus.UNCERTAIN, detail=str(error))
            if owner and send is not None:
                result = await self.cancel_child(
                    handle, send, child_uuid, ResultStatus.UNCERTAIN, '', result_future)
            return self.finish(handle, result)
        finally:
            if owner:
                self.node.authority.finish_goal(execution.execution_id)
                self.node.assignment_monitor.stop(execution.execution_id)
                self.node.state.finish(execution.execution_id, goal_key_of(handle))
                with self.lock:
                    self.running.pop(execution.execution_id, None)
                    self.cancelled.discard(goal_key_of(handle))
                if not done.done():
                    done.set_result(True)

    async def confirm_handoff(self, handle):
        request = handle.request
        locking = request.task_kind == ExecuteLocalTask.Goal.LOCK_HANDOFF
        unlocking = request.task_kind == ExecuteLocalTask.Goal.UNLOCK_HANDOFF
        if locking:
            self.phase(request.execution, 'LOCKING', handle)
        phase = 'CHECKING_UNLOCK' if unlocking else 'CHECKING_LOAD'
        self.phase(request.execution, 'CONFIRMING_LOCK' if locking else phase, handle)
        transport_unlock = unlocking and self.inputs.is_transporter(request)
        expected_load = self.store.confirmed_load(request.execution) if transport_unlock else None
        started, ros_ns = time.monotonic(), self.node.get_clock().now().nanoseconds
        deadline = started + self.assignment_wait
        while not self.closed and time.monotonic() < deadline:
            if self.cancel_requested(handle):
                return task_result(ResultStatus.CANCELED)
            self.node.authority.expire_assignment()
            with self.node.authority.lock:
                assignment = self.node.authority.assignment
            ref = request.execution
            if (assignment != (ref.assignment_id, ref.assignment_generation)
                    or not self.inputs.matches(request)):
                return task_result(ResultStatus.UNCERTAIN, 'ASSIGNMENT_STALE')
            if self.inputs.stopped_after(started, ros_ns, handoff_locked=True):
                if locking:
                    return task_result(ResultStatus.SUCCEEDED)
                if unlocking and not transport_unlock:
                    if (self.node.arm_retraction_evidence().state == 'RETRACTED'
                            and self.inputs.confirms_hold(
                                request.object_id, ToolHoldState.RELEASED,
                                ros_ns, started, None)):
                        self.phase(ref, 'UNLOCKING', handle)
                        return task_result(ResultStatus.SUCCEEDED)
                    await self.pause()
                    continue
                load = self.inputs.load_state_after(request.object_id, started, ros_ns)
                if (load in (LoadState.STOWED, LoadState.EMPTY)
                        and (not unlocking or load == expected_load)):
                    if unlocking:
                        self.phase(ref, 'UNLOCKING', handle)
                    result = task_result(ResultStatus.SUCCEEDED)
                    result.load_state = load
                    return result
            await self.pause()
        return task_result(ResultStatus.UNCERTAIN,
                           'HANDOFF_LOCK_LOST' if locking or unlocking else 'LOAD_UNKNOWN')

    async def execute_manipulation(self, handle):
        request = handle.request
        aggregate = task_result(ResultStatus.SUCCEEDED)
        started_task = time.monotonic()
        end = started_task + self.manipulation_timeout
        stowing = request.task_kind == ExecuteLocalTask.Goal.PICK_AND_STOW
        for operation, pose, expected, phase in (
                ('PICK', request.pick_pose, ToolHoldState.HELD,
                 'PICKING' if stowing else 'UNLOADING'),
                ('PLACE', request.place_pose, ToolHoldState.RELEASED,
                 'STOWING' if stowing else 'PLACING')):
            if self.cancel_requested(handle):
                aggregate.status = ResultStatus(
                    outcome=(ResultStatus.UNCERTAIN if operation == 'PLACE'
                             else ResultStatus.CANCELED))
                return aggregate
            if (self.failed or not self.inputs.matches(request)
                    or not self.manipulation.server_is_ready() or time.monotonic() >= end):
                aggregate.status = ResultStatus(
                    outcome=(ResultStatus.UNCERTAIN if operation == 'PLACE'
                             else ResultStatus.FAILED),
                    error_code='AUTHORITY_INVALID')
                return aggregate
            child = deepcopy(request.execution)
            child.parent_execution_id = request.execution.execution_id
            child.operation, child.execution_id = operation, execution_id(child, operation)
            budgets = []
            for delegated in request.budgets:
                if child.execution_id not in delegated.allowed_execution_ids:
                    continue
                consumed = sum(usage.budget_grant_id == delegated.budget_grant_id
                               for usage in aggregate.usage)
                remaining = delegated.time_budget_s - (time.monotonic() - started_task)
                if consumed < delegated.granted_attempts and remaining > 0:
                    budget = deepcopy(delegated)
                    budget.granted_attempts -= consumed
                    budget.time_budget_s = remaining
                    budgets.append(budget)
            goal = ManipulateObject.Goal(
                operation=getattr(ManipulateObject.Goal, operation), execution=child,
                peer_robot_id=request.peer_robot_id, object_id=request.object_id,
                target_pose=pose, budgets=budgets,
                has_candidate_preference=operation == 'PICK' and request.has_candidate_preference,
                candidate_preference=request.candidate_preference)
            uuid = uuid4().hex
            send = result_future = None
            response = None
            confirming_release = False
            started, started_ns = time.monotonic(), self.node.get_clock().now().nanoseconds
            previous = self.inputs.hold_revision()
            try:
                self.store.checkpoint(request.execution.execution_id, phase, uuid)
                self.phase(request.execution, phase, handle, persist=False)
                self.node.register_manipulation_goal(child, uuid, budgets)
                if self.cancel_requested(handle) or not self.inputs.matches(request):
                    aggregate.status = ResultStatus(outcome=ResultStatus.UNCERTAIN,
                                                    error_code='AUTHORITY_INVALID')
                    return aggregate
                send = self.track(self.manipulation.send_goal_async(
                    goal, goal_uuid=UUID(uuid=list(bytes.fromhex(uuid)))))
                while not self.closed and time.monotonic() < end:
                    self.node.authority.expire_assignment()
                    with self.node.authority.lock:
                        ctx = self.node.authority.context
                        authorized = ctx is not None and not ctx.revoked and ctx.goal_id == uuid
                    if (self.cancel_requested(handle) or not authorized
                            or not self.inputs.matches(request)):
                        break
                    if send.done() and result_future is None:
                        child_handle = send.result()
                        if not child_handle.accepted:
                            if operation == 'PICK':
                                aggregate.status = ResultStatus(outcome=ResultStatus.FAILED,
                                                                error_code='AUTHORITY_INVALID')
                                return aggregate
                            break
                        result_future = self.track(child_handle.get_result_async())
                    if result_future is not None and result_future.done():
                        response = result_future.result()
                        if (response.status != GoalStatus.STATUS_SUCCEEDED
                                or response.result.status.outcome != ResultStatus.SUCCEEDED
                                or response.result.object_hold_state != expected):
                            break
                        if operation == 'PLACE' and not confirming_release:
                            self.phase(request.execution, 'RELEASING', handle)
                            confirming_release = True
                        usage = response.result.usage
                        budget_ids = {budget.budget_grant_id for budget in budgets}
                        if (response.result.attempt_count == len(usage) and bool(usage)
                                and all(item.execution_id == child.execution_id
                                        and item.budget_grant_id in budget_ids
                                        and item.state == AttemptUsage.FINISHED for item in usage)
                                and self.inputs.confirms_hold(
                                    request.object_id, expected, started_ns, started, previous)):
                            aggregate.usage.extend(response.result.usage)
                            aggregate.object_hold_state = expected
                            break
                    await self.pause()
                if aggregate.object_hold_state == expected:
                    continue
            except Exception as error:
                self.node.get_logger().error(f'Manipulation {operation} uncertain: {error!r}')
            finally:
                try:
                    if send is not None and aggregate.object_hold_state != expected:
                        try:
                            self.node.revoke_manipulation_lease()
                        finally:
                            await self.cancel_child(
                                handle, send, uuid, ResultStatus.UNCERTAIN, '', result_future,
                                cancel_client=self.manipulation_cancel)
                finally:
                    self.node.finish_manipulation_goal(child.execution_id, uuid)
            error_code = ''
            if response is not None:
                child_result = response.result
                aggregate.usage.extend(child_result.usage)
                aggregate.need_reobservation_move = child_result.need_reobservation_move
                aggregate.observation_reason = child_result.observation_reason
                aggregate.observation_target = child_result.observation_target
                error_code = child_result.status.error_code
            aggregate.object_hold_state = ToolHoldState.UNKNOWN
            aggregate.status = ResultStatus(outcome=ResultStatus.UNCERTAIN, error_code=error_code,
                                            detail=f'{operation} completion evidence unavailable')
            return aggregate
        return aggregate

    async def cancel_child(self, handle, send, child_uuid, outcome, code, result_future=None,
                           *, cancel_client=None):
        """취소 ACK 대신 하위 종료와 취소 이후 실제 정지를 함께 확인합니다."""
        execution = handle.request.execution
        cancel_client = self.cancel_client if cancel_client is None else cancel_client
        started, ros_ns = time.monotonic(), self.node.get_clock().now().nanoseconds
        self.invalidate()
        self.node.assignment_monitor.stop(execution.execution_id)
        try:
            self.phase(execution, 'CANCELING', handle, persist=False)
        except Exception as error:
            # 상태/Feedback 발행 고장이 하위 취소 전송까지 막으면 안 된다.
            self.failed = True
            self.node.get_logger().error(f'Retract cancel status failed: {error!r}')
        end, next_cancel = started + self.cancel_wait, 0.0
        while not self.closed and time.monotonic() < end:
            try:
                if cancel_client.service_is_ready() and time.monotonic() >= next_cancel:
                    request = CancelGoal.Request()
                    request.goal_info.goal_id.uuid = list(bytes.fromhex(child_uuid))
                    future = self.track(cancel_client.call_async(request))
                    future.add_done_callback(self.cancel_ack)
                    next_cancel = time.monotonic() + 0.2
                if send.done() and result_future is None:
                    child = send.result()
                    if not child.accepted:
                        return task_result(outcome, code)
                    result_future = self.track(child.get_result_async())
                terminal = (result_future is not None and result_future.done()
                            and result_future.result().status in (
                                GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                GoalStatus.STATUS_CANCELED))
                if terminal and self.inputs.stopped_after(started, ros_ns):
                    return task_result(outcome, code)
            except Exception as error:
                self.node.get_logger().error(f'Retract cancel confirmation failed: {error!r}')
            await self.pause()
        return task_result(ResultStatus.UNCERTAIN, code, '하위 종료와 실제 정지를 함께 확인하지 못했습니다.')

    def cancel_ack(self, future):
        """전송 실패는 로그에 남기며 응답 자체를 실제 정지 완료로 사용하지 않습니다."""
        try:
            future.result()
        except Exception as error:
            self.node.get_logger().error(f'Retract cancel request failed: {error!r}')

    def track(self, future):
        """종료 뒤 늦은 응답도 추적해 미회수 Future 예외와 중복 결과 요청을 남기지 않습니다."""
        with self.lock:
            self.pending_futures.add(future)
        future.add_done_callback(self.observe_future)
        return future

    def observe_future(self, future):
        """실패 결과를 회수하되 실행 경로의 result()가 같은 예외를 처리할 수 있게 둡니다."""
        try:
            future.exception()
        except Exception:
            pass
        with self.lock:
            self.pending_futures.discard(future)

    def finish(self, handle, result):
        """최종 결과 커밋 후에만 상태와 Action 결과를 내보냅니다."""
        execution = handle.request.execution
        phase = {ResultStatus.SUCCEEDED: 'SUCCEEDED', ResultStatus.CANCELED: 'CANCELED',
                 ResultStatus.UNCERTAIN: 'UNCERTAIN'}.get(result.status.outcome, 'FAILED')
        try:
            saved = self.store.finish(
                execution.execution_id, phase, message_to_ordereddict(result))
        except Exception as error:
            self.failed = True
            self.invalidate()
            result = task_result(ResultStatus.UNCERTAIN, 'A3_RECORD_FAILED', str(error))
            saved, phase = message_to_ordereddict(result), 'UNCERTAIN'
        result = ExecuteLocalTask.Result()
        set_message_fields(result, deepcopy(saved))
        phase = {ResultStatus.SUCCEEDED: 'SUCCEEDED', ResultStatus.CANCELED: 'CANCELED',
                 ResultStatus.UNCERTAIN: 'UNCERTAIN'}.get(result.status.outcome, 'FAILED')
        try:
            self.phase(execution, phase, result=result, persist=False)
        except Exception as error:
            self.failed = True
            self.invalidate()
            self.node.get_logger().error(f'Operational status publish failed: {error!r}')
        return self.reply(handle, saved)

    def close(self):
        """미완료 행은 그대로 남겨 다음 시작 때 자동 재전송 대신 미확정으로 복구합니다."""
        with self.lock:
            self.closed = True
            for wake in self.waiters:
                if not wake.done():
                    wake.set_result(False)
            self.waiters.clear()
            for future in list(self.pending_futures):
                if not future.done():
                    future.cancel()
                self.observe_future(future)
        if self.client is not None:
            self.client.destroy()
        if self.manipulation is not None:
            self.manipulation.destroy()
        if self.wait_timer is not None:
            self.node.destroy_timer(self.wait_timer)
        self.store.close()
