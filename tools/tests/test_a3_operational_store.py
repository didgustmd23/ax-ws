"""실제 작업의 기록·멱등성·재시작 미확정 복구·ID 충돌을 검사합니다."""

from copy import deepcopy
from pathlib import Path
import sys

from ax_interfaces.msg import ActuationState
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ax_task_executor'))
sys.path.insert(0, str(ROOT / 'tools/tests'))
from a3_operational_helpers import retract_goal, stamp_meta, tasks_for
from ax_task_executor.operational_inputs import OperationalInputs
from ax_task_executor.operational_retract import checked_request
from ax_task_executor.operational_store import OperationalStore

UNKNOWN = {'status': {'outcome': 5, 'detail': 'restart'}}
SUCCESS = {'status': {'outcome': 1}}


@pytest.fixture
def store(tmp_path):
    value = OperationalStore(str(tmp_path / 'actual.db'), 'robot_1', UNKNOWN)
    yield value
    value.close()


def test_record_duplicate_and_changed_arguments(store):
    goal = retract_goal()
    data, digest = checked_request(goal)
    assert store.reserve(goal.execution.execution_id, digest, data)
    assert store.reserve(goal.execution.execution_id, digest, data)
    assert not store.reserve(goal.execution.execution_id, digest + 'changed', data)
    store.checkpoint(goal.execution.execution_id, 'RETRACTING', 'a' * 32)
    assert store.lookup(goal.execution.execution_id)['child_uuid'] == 'a' * 32
    assert store.finish(goal.execution.execution_id, 'SUCCEEDED', SUCCESS) == SUCCESS
    assert store.finish(goal.execution.execution_id, 'FAILED', UNKNOWN) == SUCCESS


def test_restart_pending_is_uncertain_and_blocks_new_dispatch(tmp_path):
    path = str(tmp_path / 'actual.db')
    goal = retract_goal()
    data, digest = checked_request(goal)
    first = OperationalStore(path, 'robot_1', UNKNOWN)
    first.reserve(goal.execution.execution_id, digest, data)
    first.checkpoint(goal.execution.execution_id, 'RETRACTING', 'b' * 32)
    first.close()
    second = OperationalStore(path, 'robot_1', UNKNOWN)
    try:
        row = second.lookup(goal.execution.execution_id)
        assert row['result'] == UNKNOWN
        assert row['child_uuid'] == 'b' * 32
        assert second.blocked()
        assert not second.reserve('new-execution', 'new', data)
        assert second.reserve(goal.execution.execution_id, digest, data)
    finally:
        second.close()


def test_completed_result_survives_restart_without_recovery_hold(tmp_path):
    path = str(tmp_path / 'actual.db')
    value = OperationalStore(path, 'robot_1', UNKNOWN)
    value.reserve('done', 'fingerprint', {})
    value.finish('done', 'SUCCEEDED', SUCCESS)
    value.close()
    value = OperationalStore(path, 'robot_1', UNKNOWN)
    try:
        assert value.lookup('done')['result'] == SUCCESS
        assert not value.blocked()
    finally:
        value.close()


def test_second_process_owner_cannot_mark_active_work_restarted(tmp_path):
    path = str(tmp_path / 'actual.db')
    first = OperationalStore(path, 'robot_1', UNKNOWN)
    try:
        first.reserve('active', 'fingerprint', {})
        with pytest.raises(BlockingIOError):
            OperationalStore(path, 'robot_1', UNKNOWN)
        assert first.lookup('active')['result'] is None
        other = OperationalStore(path, 'robot_2', UNKNOWN)
        other.close()
        assert first.lookup('active')['result'] is None
    finally:
        first.close()


def test_terminal_record_cannot_be_checkpointed_back_to_running(store):
    store.reserve('done', 'fingerprint', {})
    store.finish('done', 'SUCCEEDED', SUCCESS)
    with pytest.raises(ValueError):
        store.checkpoint('done', 'RETRACTING')
    assert store.lookup('done')['result'] == SUCCESS


def test_task_revision_requery_keeps_same_fingerprint():
    goal = retract_goal()
    _, first = checked_request(goal)
    goal.execution.task_revision += 1
    assert checked_request(goal)[1] == first
    goal.peer_robot_id = 'robot_3'
    assert checked_request(goal)[1] != first


@pytest.mark.parametrize('field,value', [
    ('execution_id', 'wrong'), ('assignment_id', 'asg-not-uuid'),
    ('derive_rule_version', 'bad-rule'), ('operation', 'PICK'), ('attempt_index', 1)])
def test_invalid_real_execution_identity_rejected(field, value):
    goal = retract_goal()
    setattr(goal.execution, field, value)
    with pytest.raises(ValueError):
        checked_request(goal)


def inputs_with_goal():
    goal = retract_goal()
    value = OperationalInputs('robot_1', lambda: 20_000_000_000, lambda: 100.0)
    tasks = tasks_for(goal)
    stamp_meta(tasks.meta)
    value.on_tasks(tasks)
    return value, goal, tasks


def test_actual_task_membership_and_peer_are_required():
    value, goal, _ = inputs_with_goal()
    assert value.matches(goal)
    goal.peer_robot_id = 'robot_3'
    assert not value.matches(goal)


@pytest.mark.parametrize('change', ['hold', 'deferred', 'generation', 'role', 'revision'])
def test_held_or_mismatched_task_cannot_authorize_retraction(change):
    value, goal, tasks = inputs_with_goal()
    task = tasks.tasks[0]
    if change == 'hold':
        task.hold_ids = ['hold-pending']
    elif change == 'deferred':
        task.deferred = True
    elif change == 'generation':
        task.assignment_generation += 1
    elif change == 'role':
        task.manipulator_robot_id = 'robot_2'
    else:
        task.task_revision += 1
    value.on_tasks(tasks)
    assert not value.matches(goal)


def test_retired_task_session_does_not_replace_current_hold():
    value, goal, tasks = inputs_with_goal()
    old = deepcopy(tasks)
    tasks.meta.source_session_id = 'new-session'
    tasks.tasks[0].hold_ids = ['hold-now']
    value.on_tasks(tasks)
    value.on_tasks(old)
    assert not value.matches(goal)


def test_cancel_ack_is_not_actual_stop_and_old_stop_is_not_reused():
    value, _, _ = inputs_with_goal()
    assert not value.stopped_after(99.0, 19_000_000_000)
    message = ActuationState(robot_id='robot_1', state=ActuationState.STOPPED)
    stamp_meta(message.meta, schema=2)
    value.on_stop(message)
    assert value.stopped_after(99.0, 19_000_000_000)
    assert not value.stopped_after(100.0, 20_000_000_000)
    message.linear_speed = 0.5
    value.on_stop(message)
    assert not value.stopped_after(99.0, 19_000_000_000)
