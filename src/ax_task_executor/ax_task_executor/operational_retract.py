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
from ax_interfaces.action import ExecuteLocalTask, ProtectedArmTrajectory
from ax_interfaces.msg import ActuationState, ExecutionRef, GroupTaskList, ResultStatus
from ax_interfaces.msg import RobotTaskStatus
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


def checked_request(request):
    """D-03 실행 번호와 실제 후퇴 요청의 구조를 검사합니다. 새 실행 번호는 만들지 않습니다."""
    ref = request.execution
    if (request.task_kind != ExecuteLocalTask.Goal.RETRACT_ARM or ref.operation != 'RETRACT_ARM'
            or ref.derive_rule_version != 'derive-v1' or ref.attempt_index != 0
            or not re.fullmatch(r'team_[0-9]+', ref.team_id)
            or not ref.step_key or ref.task_revision <= 0
            or ref.assignment_generation <= 0 or request.map_revision <= 0
            or request.pick_pose != PoseStamped() or request.place_pose != PoseStamped()):
        raise ValueError('invalid operational RETRACT_ARM request')
    for name, prefix in (('task_id', 'task-'), ('assignment_id', 'asg-'),
                         ('root_execution_id', 'exec-')):
        value = getattr(ref, name)
        parsed = ParsedUUID(value[len(prefix):]) if value.startswith(prefix) else None
        if parsed is None or parsed.version != 4 or str(parsed) != value[len(prefix):]:
            raise ValueError('invalid execution identity')
    data = {'root_execution_id': ref.root_execution_id, 'step_key': ref.step_key,
            'operation': ref.operation, 'attempt_index': ref.attempt_index}
    expected = hashlib.sha256(json.dumps(
        data, ensure_ascii=False, sort_keys=True, separators=(',', ':')).encode()).hexdigest()[:32]
    if ref.execution_id != expected:
        raise ValueError('execution_id does not match derive-v1')
    data = message_to_ordereddict(request)
    fingerprint_data = deepcopy(data)
    # 같은 실행의 재조회는 task_revision만 달라도 기존 결과로 연결한다.
    fingerprint_data['execution'].pop('task_revision')
    return data, json.dumps(fingerprint_data, sort_keys=True, separators=(',', ':'))


class OperationalRetract:
    """실제 후퇴만 조건부 지원하며 모의 CONFIRM_LOAD의 결과 계산과 원장을 분리합니다."""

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
        self.duration = float(parameter('retraction_duration_s', 2.0))
        self.timeout = float(parameter('retraction_timeout_s', 15.0))
        self.assignment_wait = float(parameter('assignment_wait_s', 2.0))
        self.cancel_wait = float(parameter('retraction_cancel_wait_s', 3.0))
        if (not all(math.isfinite(v) and v > 0 for v in
                    (self.duration, self.timeout, self.assignment_wait, self.cancel_wait))
                or self.timeout < self.duration + 0.5 or self.timeout > 120
                or self.cancel_wait > 30 or self.assignment_wait > 10):
            raise ValueError('invalid operational retraction timing')
        path = parameter('operational_db', '')
        path = path or node.get_parameter('execution_db').value + '.operational.sqlite3'
        interrupted = message_to_ordereddict(task_result(
            ResultStatus.UNCERTAIN, detail='재시작 전 실제 작업의 완료를 확인하지 못했습니다. 재전송하지 않습니다.'))
        self.store = OperationalStore(path, node.robot_id, interrupted)
        self.inputs = OperationalInputs(node.robot_id, lambda: node.get_clock().now().nanoseconds)
        self.client = self.cancel_client = None
        self.wait_timer = None
        if self.enabled:
            base = f'/ax/{node.robot_id}/arm/execute_trajectory'
            self.client = ActionClient(node, ProtectedArmTrajectory, base,
                                       callback_group=node.action_group)
            self.cancel_client = node.create_client(
                CancelGoal, base + '/_action/cancel_goal', callback_group=node.action_group)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(GroupTaskList, '/ax/fleet/tasks', self.inputs.on_tasks, qos)
            node.create_subscription(ActuationState, f'/ax/{node.robot_id}/safety/actuation_state',
                                     self.inputs.on_stop, qos)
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

    def accept(self, request):
        """실제 요청을 먼저 영속화하고 동일 실행 ID의 인자 변경·모의 원장 충돌을 거절합니다."""
        claimed = False
        try:
            data, fingerprint = checked_request(request)
            existing = self.store.lookup(request.execution.execution_id)
            replay = existing is not None and existing['result'] is not None
            if existing and existing['fingerprint'] != fingerprint:
                return GoalResponse.REJECT
            if not replay and (not self.enabled or self.closed or self.failed
                               or self.store.blocked()
                               or not isinstance(self.node.authority, RuntimeAuthority)
                               or not self.node.arm_retraction.approved
                               or not self.inputs.matches(request)):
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
        set_message_fields(result, data)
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
            fresh = self.node.arm_retraction_evidence().reason in (
                'CONFIRMED', 'POSE_MISMATCH', 'ARM_MOVING', 'STOP_WINDOW_INCOMPLETE')
            if (self.failed or not fresh or not self.inputs.matches(handle.request)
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

    async def cancel_child(self, handle, send, child_uuid, outcome, code, result_future=None):
        """취소 ACK 대신 하위 종료와 취소 이후 실제 정지를 함께 확인합니다."""
        execution = handle.request.execution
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
                if self.cancel_client.service_is_ready() and time.monotonic() >= next_cancel:
                    request = CancelGoal.Request()
                    request.goal_info.goal_id.uuid = list(bytes.fromhex(child_uuid))
                    future = self.track(self.cancel_client.call_async(request))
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
        set_message_fields(result, saved)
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
        if self.wait_timer is not None:
            self.node.destroy_timer(self.wait_timer)
        self.store.close()
