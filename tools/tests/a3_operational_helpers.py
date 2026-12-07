"""실제 A3 작업 시험용 계약 요청을 만들며 승인 자세나 실제 배정을 대신하지 않습니다."""

from pathlib import Path
import sys
from uuid import uuid4

from ax_interfaces.action import ExecuteLocalTask
from ax_interfaces.msg import GroupTaskList, GroupTaskStatus

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ax_fleet_manager'))
from ax_fleet_manager.execution_ids import make_execution_id


def retract_goal():
    """실제 D-03 생성 함수로 유효한 시험 실행 번호를 만듭니다."""
    goal = ExecuteLocalTask.Goal(task_kind=ExecuteLocalTask.Goal.RETRACT_ARM,
                                 peer_robot_id='robot_2', map_revision=3)
    ref = goal.execution
    ref.team_id, ref.task_id = 'team_1', 'task-' + str(uuid4())
    ref.task_revision = ref.assignment_generation = 1
    ref.assignment_id = 'asg-' + str(uuid4())
    ref.root_execution_id = 'exec-' + str(uuid4())
    ref.step_key, ref.operation, ref.derive_rule_version = 'retract', 'RETRACT_ARM', 'derive-v1'
    ref.execution_id = make_execution_id(ref.root_execution_id, ref.step_key, ref.operation, 0)
    return goal


def tasks_for(goal):
    """D2가 실제로 제공해야 할 작업 목록을 시험 데이터로 구성합니다."""
    ref = goal.execution
    return GroupTaskList(tasks=[GroupTaskStatus(
        team_id=ref.team_id, task_id=ref.task_id, task_revision=ref.task_revision,
        state=GroupTaskStatus.RUNNING, manipulator_robot_id='robot_1',
        transporter_robot_id='robot_2', assignment_generation=ref.assignment_generation)])


def stamp_meta(meta, stamp_ns=20_000_000_000, schema=1, session='test-session', revision=1):
    """신선한 계약 메타를 만들며 실제 생산자 인증이나 운영 근거라고 주장하지 않습니다."""
    meta.header.stamp.sec, meta.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    meta.schema_version, meta.source_id = schema, 'test_counterpart'
    meta.source_session_id, meta.revision, meta.valid = session, revision, True
