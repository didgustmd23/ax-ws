"""A3 ExecuteLocalTask와 C4 ManipulateObject Action 사이의 내부 dispatcher."""

import json
import time

from ax_interfaces.action import ExecuteLocalTask, ManipulateObject
from ax_interfaces.msg import ResultStatus
from rclpy.action import ActionClient
from rclpy.action import CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.task import Future
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields


class ManipulationDispatcher:
    """배정 확인·C4 Goal·A3 원장 수명을 하나의 실행 경로로 묶습니다."""

    TASK_OPERATIONS = {
        ExecuteLocalTask.Goal.PICK_AND_STOW: ManipulateObject.Goal.PICK,
        ExecuteLocalTask.Goal.UNLOAD_AND_PLACE: ManipulateObject.Goal.PLACE,
    }

    def __init__(self, node):
        self.node = node
        self.assignment_wait_s = 2.0
        self.timeout_s = 30.0
        self.client = ActionClient(
            node, ManipulateObject,
            f'/ax/{node.robot_id}/manipulation/execute',
            callback_group=node.action_group)
        self._cancelled = set()

    def accept(self, request):
        # C4가 재검증할 수 있도록 execution, peer, object, pose를 모두 요구합니다.
        if request.task_kind not in self.TASK_OPERATIONS:
            return GoalResponse.REJECT
        execution = request.execution
        if (not execution.execution_id or not execution.assignment_id
                or execution.assignment_generation <= 0 or not request.object_id
                or not request.peer_robot_id):
            return GoalResponse.REJECT
        operation = self.TASK_OPERATIONS[request.task_kind]
        pose = request.pick_pose if operation == ManipulateObject.Goal.PICK else request.place_pose
        if not pose.header.frame_id:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def admitted(self, _handle):
        # 실제 C4 UUID는 send_goal_async가 반환한 뒤에만 알 수 있으므로 여기서는 기록하지 않습니다.
        return None

    def cancel(self, handle):
        # 실행 중인 child Goal은 execute 루프가 cancel ACK를 확인한 뒤 정리합니다.
        self._cancelled.add(self._goal_key(handle))
        return CancelResponse.ACCEPT

    async def execute(self, handle):
        execution = handle.request.execution
        key = self._goal_key(handle)
        child = None
        registered = False
        claimed = False
        try:
            cached = self.node.store.cached_result(execution.execution_id)
            if cached is not None:
                result = ExecuteLocalTask.Result()
                set_message_fields(result, cached)
                self._finish_handle(handle, result)
                return result

            request_fingerprint = json.dumps(
                message_to_ordereddict(handle.request), sort_keys=True,
                separators=(',', ':'))
            if not self.node.store.reserve(execution.execution_id,
                                           request_fingerprint, 'OPERATIONAL'):
                return self._failed(handle, 'EXECUTION_ID_CONFLICT')
            claimed = self.node.state.claim(execution.execution_id, False)[1]
            self.node.start_task_authority(execution)
            if not await self._wait_for_assignment(handle, execution):
                return self._failed(handle, 'ASSIGNMENT_STALE')

            if not self.client.wait_for_server(timeout_sec=1.0):
                return self._failed(handle, 'C4_UNAVAILABLE')
            goal = self._make_goal(handle.request)
            send_future = self.client.send_goal_async(goal)
            child = await self._wait_future(send_future, 1.0, handle)
            if child is None or not child.accepted:
                return self._failed(handle, 'C4_GOAL_REJECTED')

            child_uuid = bytes(child.goal_id.uuid).hex()
            self.node.register_manipulation_goal(
                execution, child_uuid, goal.budgets)
            registered = True
            result_future = child.get_result_async()
            deadline = time.monotonic() + self.timeout_s
            while not result_future.done():
                if (handle.is_cancel_requested or key in self._cancelled
                        or not self._authority_valid(execution)):
                    await self._cancel_child(child, result_future)
                    return self._failed(handle, 'CANCEL_UNCERTAIN')
                if time.monotonic() >= deadline:
                    await self._cancel_child(child, result_future)
                    return self._failed(handle, 'C4_TIMEOUT')
                await self._pause(0.05)

            response = result_future.result()
            result = self._map_result(response.result)
            return self._finish(handle, execution, child_uuid, result)
        except Exception as error:
            self.node.get_logger().error(f'A3 C4 dispatcher failed: {error!r}')
            return self._failed(handle, 'DISPATCHER_UNCERTAIN', str(error))
        finally:
            if registered:
                self.node.finish_manipulation_goal(execution.execution_id,
                                                   bytes(child.goal_id.uuid).hex())
            self.node.stop_task_authority(execution.execution_id)
            if claimed:
                self.node.state.release(execution.execution_id)
            self._cancelled.discard(key)

    def _make_goal(self, request):
        # ExecuteLocalTask의 작업별 pose만 C4 계약의 단일 target_pose로 변환합니다.
        operation = self.TASK_OPERATIONS[request.task_kind]
        pose = request.pick_pose if operation == ManipulateObject.Goal.PICK else request.place_pose
        goal = ManipulateObject.Goal()
        goal.peer_robot_id = request.peer_robot_id
        goal.execution = request.execution
        # 상위 A3 단계명은 PICK_AND_STOW/UNLOAD_AND_PLACE이지만 C4의
        # ExecutionRef.operation은 실제 하위 동작 PICK/PLACE로 정규화합니다.
        goal.execution.operation = ('PICK' if operation == ManipulateObject.Goal.PICK
                                    else 'PLACE')
        goal.object_id = request.object_id
        goal.operation = operation
        goal.target_pose = pose
        goal.budgets = request.budgets
        goal.lease_generation = 0
        goal.has_candidate_preference = False
        return goal

    async def _wait_for_assignment(self, handle, execution):
        deadline = time.monotonic() + self.assignment_wait_s
        while time.monotonic() < deadline:
            if handle.is_cancel_requested:
                return False
            with self.node.authority.lock:
                if self.node.authority.assignment == (
                        execution.assignment_id, execution.assignment_generation):
                    return True
            await self._pause(0.05)
        return False

    async def _wait_future(self, future, timeout_s, handle):
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            if handle is not None and handle.is_cancel_requested:
                return None
            await self._pause(0.02)
        return future.result() if future.done() else None

    async def _cancel_child(self, child, result_future):
        cancel_future = child.cancel_goal_async()
        await self._wait_future(cancel_future, 1.0, None)
        if not result_future.done():
            return

    async def _pause(self, seconds):
        # rclpy Action callback에는 asyncio event loop이 없으므로 ROS Future와
        # STEADY timer로 양보하여 다른 lease·assignment callback을 계속 처리합니다.
        wake = Future()
        timer = self.node.create_timer(
            seconds, lambda: wake.set_result(True) if not wake.done() else None,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
            callback_group=self.node.action_group)
        try:
            await wake
        finally:
            self.node.destroy_timer(timer)

    def _authority_valid(self, execution):
        with self.node.authority.lock:
            context = self.node.authority.context
            return (self.node.authority.assignment ==
                    (execution.assignment_id, execution.assignment_generation)
                    and context is not None and not context.revoked)

    def _map_result(self, c4_result):
        result = ExecuteLocalTask.Result()
        result.status = c4_result.status
        result.load_state = c4_result.object_hold_state
        result.object_hold_state = c4_result.object_hold_state
        result.usage = c4_result.usage
        result.need_reobservation_move = c4_result.need_reobservation_move
        result.observation_reason = c4_result.observation_reason
        return result

    def _failed(self, handle, code, detail=''):
        result = ExecuteLocalTask.Result()
        result.status.outcome = (
            ResultStatus.UNCERTAIN if 'UNCERTAIN' in code else ResultStatus.FAILED)
        result.status.error_code = code
        result.status.detail = detail
        self._finish_handle(handle, result)
        return result

    def _finish(self, handle, execution, child_uuid, result):
        saved = self.node.store.result(
            execution.execution_id, lambda _value: message_to_ordereddict(result))
        final = ExecuteLocalTask.Result()
        set_message_fields(final, saved)
        self._finish_handle(handle, final)
        return final

    @staticmethod
    def _finish_handle(handle, result):
        if result.status.outcome == ResultStatus.SUCCEEDED:
            handle.succeed()
        elif result.status.outcome == ResultStatus.CANCELED and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()

    @staticmethod
    def _goal_key(handle):
        return bytes(handle.goal_id.uuid).hex()
