"""Send D2's reserved local action UUID to A3 and return its outcome to D2."""

from copy import deepcopy
from uuid import UUID as PythonUUID

from action_msgs.msg import GoalStatus
from ax_interfaces.action import ExecuteLocalTask
from rclpy.action import ActionClient
from rosidl_runtime_py.set_message import set_message_fields
from unique_identifier_msgs.msg import UUID

from . import group_model as gm
from .group_events import DispatchFailed, GoalResponse, StepResult
from .ports import LocalTaskPort, PortError, local_task_goal_fields


class A3ActionPort(LocalTaskPort):
    evidence_kind = gm.EVIDENCE_LOCAL_TASK
    physical_operations = frozenset(('PICK_AND_STOW', 'UNLOAD_AND_PLACE', 'RETRACT_ARM',
                                     'LOCK_HANDOFF', 'CONFIRM_LOAD', 'UNLOCK_HANDOFF'))

    def __init__(self, node, robots, inputs, event_sink):
        self.clients = {
            robot: ActionClient(node, ExecuteLocalTask, f'/ax/{robot}/executor/execute_local_task')
            for robot in robots
        }
        self.inputs = inputs
        self.emit = event_sink
        self.active = {}
        self.cancel_requested = set()

    def supported(self, mode, live_kinds=()):
        return mode == gm.MODE_DEVELOPMENT_MIXED and self.evidence_kind in live_kinds

    @staticmethod
    def complete_input(prepared):
        return (isinstance(prepared, dict)
                and set(prepared) == {'pick_pose', 'place_pose', 'budgets'}
                and isinstance(prepared['pick_pose'], dict) and isinstance(prepared['place_pose'], dict)
                and isinstance(prepared['budgets'], list) and bool(prepared['budgets']))

    def dispatch(self, intent, goal_uuid):
        if intent.operation not in self.physical_operations:
            raise PortError(f'A3_PHYSICAL_OPERATION_UNAVAILABLE:{intent.operation}', uncertain=False)
        client = self.clients.get(intent.robot_id)
        if client is None or not client.server_is_ready():
            raise PortError('A3_ACTION_UNAVAILABLE', uncertain=False)
        fields = {key: value for key, value in local_task_goal_fields(intent).items()
                  if value is not None}
        if intent.operation in ('PICK_AND_STOW', 'UNLOAD_AND_PLACE'):
            prepared = self.inputs.get(intent.execution['execution_id'])
            if not self.complete_input(prepared):
                raise PortError('A3_VERIFIED_TARGETS_AND_BUDGETS_REQUIRED', uncertain=False)
            fields.update(deepcopy(prepared))
        try:
            goal = ExecuteLocalTask.Goal()
            set_message_fields(goal, fields)
            uuid = UUID(uuid=list(PythonUUID(goal_uuid).bytes))
        except (AttributeError, TypeError, ValueError, AssertionError) as error:
            raise PortError('A3_INVALID_GOAL_INPUT', uncertain=False) from error
        try:
            pending = client.send_goal_async(goal, goal_uuid=uuid)
        except Exception as error:
            raise PortError('A3_ACTION_SEND_FAILED', uncertain=True) from error
        self.active[goal_uuid] = None
        pending.add_done_callback(lambda future: self._accepted(intent, goal_uuid, future))

    def _forget(self, goal_uuid):
        self.active.pop(goal_uuid, None)
        self.cancel_requested.discard(goal_uuid)

    def _accepted(self, intent, goal_uuid, future):
        try:
            handle = future.result()
            accepted = handle.accepted
            terminal = handle.get_result_async() if accepted else None
        except Exception:
            self._forget(goal_uuid)
            self.emit(intent.task_id, DispatchFailed(intent.execution['execution_id'], True,
                                                     'A3_GOAL_RESPONSE_UNCERTAIN'))
            return
        self.emit(intent.task_id, GoalResponse(goal_uuid, accepted, self.provenance))
        if not accepted:
            self._forget(goal_uuid)
            return
        self.active[goal_uuid] = handle
        terminal.add_done_callback(lambda result: self._result(intent, goal_uuid, result))
        if goal_uuid in self.cancel_requested and goal_uuid in self.active:
            self._send_cancel(intent, handle)

    def _result(self, intent, goal_uuid, future):
        self._forget(goal_uuid)
        try:
            response = future.result()
            result = response.result
            outcome = result.status.outcome
            if (outcome not in gm.OUTCOMES or (outcome == gm.OUTCOME_SUCCEEDED
                                              and response.status != GoalStatus.STATUS_SUCCEEDED)):
                outcome = gm.OUTCOME_UNCERTAIN
            event = StepResult(goal_uuid, intent.robot_id, outcome, self.provenance,
                               result.status.error_code, result.object_hold_state, result.load_state)
        except Exception:
            event = StepResult(goal_uuid, intent.robot_id, gm.OUTCOME_UNCERTAIN,
                               self.provenance, 'A3_RESULT_UNAVAILABLE')
        self.emit(intent.task_id, event)

    def _send_cancel(self, intent, handle):
        try:
            future = handle.cancel_goal_async()
        except Exception:
            self.emit(intent.task_id, DispatchFailed(intent.execution['execution_id'], True,
                                                     'A3_CANCEL_SEND_FAILED'))
            return

        def observe_cancel(done):
            try:
                done.result()
            except Exception:
                self.emit(intent.task_id, DispatchFailed(intent.execution['execution_id'], True,
                                                         'A3_CANCEL_RESPONSE_UNAVAILABLE'))

        future.add_done_callback(observe_cancel)

    def cancel(self, intent):
        if intent.goal_uuid not in self.active:
            raise PortError('A3_GOAL_HANDLE_UNAVAILABLE', uncertain=True)
        if intent.goal_uuid in self.cancel_requested:
            return
        self.cancel_requested.add(intent.goal_uuid)
        handle = self.active[intent.goal_uuid]
        if handle is not None:
            self._send_cancel(intent, handle)

    def close(self):
        for client in self.clients.values():
            client.destroy()
