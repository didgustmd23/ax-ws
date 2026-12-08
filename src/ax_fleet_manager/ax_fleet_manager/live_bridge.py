"""D2 live 연결 결합(ROS 없음): D1 주행 원장 polling·재시작 재대조·A4 정지 관측 전달·진단 노트.

live 연결 노드(S2)가 같은 스레드(SingleThreadedExecutor)에서 주기적으로 부른다. 이 모듈은 rclpy를
import하지 않으며 D1 NavigationClient는 duck-typing(get_execution·reconcile·stopped_after_arrival)으로 쓴다.

- 주행 결과: D1 원장 행(get_execution)의 상태가 바뀐 때만 D2 사건을 만든다. polling 사이에 ACTIVE를
  건너뛰고 종료 상태가 되어도 GoalResponse(수락) → StepResult 순서로 만든다(REJECTED는 수락 없이 FAILED).
  ARRIVED는 Nav2 도착일 뿐이며 정지 근거가 아니다(D2 게이트는 A4 정지 관측으로 따로 판정).
- 재시작 재대조: 복원으로 UNCERTAIN이 된 주행 단계의 D1 행이 비종료면 reconcile()을 로봇마다 한 건씩
  부르고, 응답 뒤 get_execution을 다시 읽어 판정한다. 원장이 그대로면 RECONCILE_INCONCLUSIVE, 기한을
  넘기면 RECONCILE_TIMEOUT 노트를 남기고 단계는 UNCERTAIN으로 둔다. RESTORED_UNRECONCILED·UNCERTAIN을
  자동으로 풀지 않는다(해제는 D4 보류 생명주기 몫, 미구현).
- 정지 진단: stopped_after_arrival은 D2 판정에 쓰지 않고 진단 노트로만 남긴다.
- A4 정지 관측: 형식 거절(actuation_rejection) 뒤 그 로봇이 배정된 진행 중 작업에만 전달한다.
- 기한·재시도 간격 기본값은 개발 가정값이며 운영 기준이 아니다.
"""
from collections import Counter, deque

from . import group_model as gm
from .dev_fixtures import standard_plan_dicts
from .group_events import AssignRoles, GoalResponse, ObservationReceived, StartTask
from .inventory import parse_catalog
from .live_adapters import actuation_observation, actuation_rejection, d1_result_event
from .runtime import boottime_s
from .task_store import StoreError

# polling 대상 D2 단계 상태(결과를 아직 받지 않은 주행 단계)
POLL_STATUSES = ('RESERVED', 'SENT', 'ACCEPTED', 'UNCERTAIN')
# 수락 응답(GoalResponse)을 받을 수 있는 D2 단계 상태
ACCEPTABLE_STATUSES = ('RESERVED', 'SENT')
# D1 원장 상태 분류(navigation_execution.ExecutionLedger)
D1_ACCEPTED_STATES = ('ACTIVE', 'CANCEL_REQUESTED')
D1_RESULT_STATES = ('ARRIVED', 'CANCELED', 'ABORTED')
D1_TERMINAL_STATES = D1_RESULT_STATES + ('REJECTED',)
# 재시작 뒤 D1 reconcile 대상(보냈을 수 있고 결과가 원장에 없음)
D1_RECONCILABLE_STATES = ('SENDING', 'ACTIVE', 'CANCEL_REQUESTED', 'UNKNOWN')


# D1 원장 행 → D2 사건 목록(순서 그대로 처리). accept_pending이면 D2 단계가 아직 수락 응답을 받지 않았다.
# ACTIVE·취소 요청 중은 수락만, 종료(도착·취소·중단)는 수락(필요 시) 뒤 결과, 거절은 결과(FAILED)만,
# UNKNOWN은 수락 없이 결과(UNCERTAIN). 그 밖(PREPARED·SENDING)은 사건 없음.
# step_uncertain이면(재시작 복원·시간초과로 이미 미확정) UNKNOWN은 새 정보가 아니므로 넘기지 않는다.
# 그래야 뒤에 재대조로 확인한 실제 종료 결과가 기록된다(엔진은 LATE_RESULT_RECORDED로 기록만)
def d1_events(row, robot_id, accept_pending, step_uncertain=False):
    state = row.get('state')
    events = []

    if accept_pending and (state in D1_ACCEPTED_STATES or state in D1_RESULT_STATES):
        events.append(GoalResponse(row['goal_uuid'], True, gm.PROVENANCE_LIVE))

    if not (state == 'UNKNOWN' and step_uncertain):
        result = d1_result_event(row, robot_id)
        if result is not None:
            events.append(result)

    return events


class LiveBridge:
    """runtime과 D1 클라이언트({robot_id: NavigationClient})를 잇는 결합(같은 스레드 전용)."""

    # 결합 준비. note_log는 노트 문자열을 받는 로그 함수(노드 logger), 시계는 CLOCK_BOOTTIME 초
    def __init__(self, runtime, clients, clock=boottime_s, note_log=None,
                 reconcile_timeout_s=10.0, reconcile_retry_s=5.0, reconcile_max_attempts=3,
                 unavailable_retry_s=1.0, stop_diag_window_s=30.0):
        self.runtime = runtime
        self.clients = dict(clients)
        self.clock = clock
        self.note_log = note_log
        self.reconcile_timeout_s = reconcile_timeout_s
        self.reconcile_retry_s = reconcile_retry_s
        self.reconcile_max_attempts = reconcile_max_attempts
        self.unavailable_retry_s = unavailable_retry_s
        self.stop_diag_window_s = stop_diag_window_s

        # 실행 ID별로 마지막에 사건으로 바꾼 D1 상태(같은 상태는 다시 보내지 않음)
        self.seen_states = {}
        # 로봇별 재대조 대기열(작업 ID, 실행 ID)과 진행 중 요청, 실행 ID별 시도 횟수·다음 시도 시각
        self.reconcile_queue = {}
        self.reconcile_pending = {}
        self.reconcile_attempts = Counter()
        self.reconcile_timed_out = set()
        self.reconcile_next_try = {}
        # 정지 진단 중인 도착(실행 ID → 진단 기록)
        self.stop_diags = {}
        # 형식 거절된 A4 메시지 사유별 횟수, 노트 기록 실패 횟수
        self.actuation_rejected = Counter()
        self.note_failures = 0

    # 진단 노트: 원장 사건(Note) + runtime.notes + 로그. 원장 쓰기 실패는 횟수만 센다(판정에 쓰지 않는 기록)
    def note(self, task_id, code, **detail):
        self.runtime.notes.append((code, task_id, detail))

        try:
            self.runtime.store.record_note(task_id, code, detail)
        except StoreError:
            self.note_failures += 1

        if self.note_log is not None:
            self.note_log(f'{code} task={task_id} {detail}')

    # 주행 단계 목록: (작업 ID, 단계 기록, 로봇 ID)
    def _navigation_runs(self, statuses):
        for task_id, state in list(self.runtime.registry.states.items()):
            if state.assignment is None:
                continue
            for plan_step in state.spec.steps:
                if plan_step.operation != 'NAVIGATE_TO':
                    continue
                run = state.steps[plan_step.step_key]
                if run.execution_id and run.status in statuses:
                    yield task_id, run, state.assignment.robot_for(plan_step.robot_role)

    # D1 원장 행 조회(클라이언트 없음·조회 실패는 None과 구분해 예외 대신 사유를 돌려준다)
    def _read(self, robot_id, execution_id):
        client = self.clients.get(robot_id)
        if client is None:
            return None, 'D1_CLIENT_MISSING'

        try:
            return client.get_execution(execution_id), None
        except Exception as error:  # noqa: BLE001 - D1 조회 예외 종류는 계약 밖
            return None, f'D1_READ_FAILED:{type(error).__name__}'

    # 결과를 기다리는 주행 단계마다 D1 원장을 읽어 상태가 바뀐 때만 사건을 만든다
    def poll(self):
        for task_id, run, robot_id in list(self._navigation_runs(POLL_STATUSES)):
            if run.outcome != -1:
                continue

            row, problem = self._read(robot_id, run.execution_id)
            if row is None:
                if problem is not None and self.seen_states.get(run.execution_id) != problem:
                    self.seen_states[run.execution_id] = problem
                    self.note(task_id, problem, execution_id=run.execution_id, robot_id=robot_id)
                continue

            if self.seen_states.get(run.execution_id) == row['state']:
                continue
            self.seen_states[run.execution_id] = row['state']

            events = d1_events(row, robot_id, run.status in ACCEPTABLE_STATUSES,
                               run.status == 'UNCERTAIN')
            for event in events:
                self.runtime.handle(task_id, event)

            if row['state'] == 'ARRIVED':
                self._start_stop_diag(task_id, run.step_key, run.execution_id, robot_id)

        self._diagnose_stops()

    # 재시작 직후 1회: 복원으로 UNCERTAIN이 된 주행 단계를 재대조 대기열에 넣는다
    def start_reconciliation(self):
        for task_id, run, robot_id in list(self._navigation_runs(('UNCERTAIN',))):
            if run.outcome != -1:
                continue
            self.reconcile_queue.setdefault(robot_id, deque()).append((task_id, run.execution_id))

    # 재대조 한 단계 진행(주기 호출). 로봇마다 진행 중 요청은 하나(D1 pending_reconciliation)
    def step_reconciliation(self):
        now = self.clock()

        for robot_id in sorted(set(self.reconcile_queue) | set(self.reconcile_pending)):
            pending = self.reconcile_pending.get(robot_id)
            if pending is not None:
                self._check_pending(robot_id, pending, now)
                continue

            queue = self.reconcile_queue.get(robot_id)
            if queue:
                self._start_next(robot_id, queue, now)

    # 대기열 첫 실행의 D1 행을 보고 reconcile을 시작하거나(비종료) 대기열에서 뺀다
    def _start_next(self, robot_id, queue, now):
        task_id, execution_id = queue[0]
        if self.reconcile_next_try.get(execution_id, 0.0) > now:
            return

        row, problem = self._read(robot_id, execution_id)
        if row is None:
            queue.popleft()
            self.note(task_id, problem or 'D1_EXECUTION_ABSENT', execution_id=execution_id,
                      robot_id=robot_id)
            return

        state = row['state']
        if state == 'PREPARED':
            queue.popleft()
            self.note(task_id, 'D1_PREPARED_NOT_SENT_UNCONFIRMED', execution_id=execution_id,
                      robot_id=robot_id)
            return

        if state not in D1_RECONCILABLE_STATES:
            # 이미 종료: poll이 사건으로 넘긴다(엔진은 LATE_RESULT_RECORDED로 기록만)
            queue.popleft()
            self.note(task_id, 'RECONCILE_NOT_NEEDED', execution_id=execution_id, state=state)
            return

        try:
            future = self.clients[robot_id].reconcile(execution_id)
        except ValueError as error:
            queue.popleft()
            self.note(task_id, 'RECONCILE_REJECTED', execution_id=execution_id,
                      error=str(error))
            return
        except RuntimeError as error:
            # GetResult 서비스 미준비·대기 요청 있음: 간격을 두고 다시 시도
            if self.reconcile_next_try.get(execution_id) is None:
                self.note(task_id, 'RECONCILE_UNAVAILABLE', execution_id=execution_id,
                          error=str(error))
            self.reconcile_next_try[execution_id] = now + self.unavailable_retry_s
            return

        queue.popleft()
        self.reconcile_attempts[execution_id] += 1
        self.reconcile_pending[robot_id] = {
            'task_id': task_id, 'execution_id': execution_id, 'future': future,
            'deadline': now + self.reconcile_timeout_s, 'timed_out': False,
        }

    # 진행 중 reconcile 확인: 끝났으면 원장을 다시 읽어 판정, 기한을 넘겼으면 노트(요청은 D1에 남는다)
    def _check_pending(self, robot_id, pending, now):
        task_id, execution_id = pending['task_id'], pending['execution_id']

        if not pending['future'].done():
            if now > pending['deadline'] and not pending['timed_out']:
                pending['timed_out'] = True
                self.reconcile_timed_out.add(execution_id)
                self.note(task_id, 'RECONCILE_TIMEOUT', execution_id=execution_id,
                          robot_id=robot_id, timeout_s=self.reconcile_timeout_s)
            return

        del self.reconcile_pending[robot_id]
        row, problem = self._read(robot_id, execution_id)
        state = row['state'] if row is not None else problem

        if row is not None and state in D1_TERMINAL_STATES:
            self.note(task_id, 'RECONCILED', execution_id=execution_id, state=state,
                      late=execution_id in self.reconcile_timed_out)
            self.reconcile_timed_out.discard(execution_id)
            return

        self.note(task_id, 'RECONCILE_INCONCLUSIVE', execution_id=execution_id, state=state,
                  attempt=self.reconcile_attempts[execution_id])
        if self.reconcile_attempts[execution_id] < self.reconcile_max_attempts:
            self.reconcile_next_try[execution_id] = now + self.reconcile_retry_s
            self.reconcile_queue.setdefault(robot_id, deque()).append((task_id, execution_id))
        else:
            self.note(task_id, 'RECONCILE_GAVE_UP', execution_id=execution_id,
                      attempts=self.reconcile_attempts[execution_id])
            self.reconcile_timed_out.discard(execution_id)

    # 도착 결과를 넘긴 주행의 정지 진단 시작(D1 stopped_after_arrival, 판정에 쓰지 않음)
    def _start_stop_diag(self, task_id, step_key, execution_id, robot_id):
        state = self.runtime.registry.states[task_id]
        dependents = tuple(step.step_key for step in state.spec.steps
                           if step_key in step.depends_on)
        self.stop_diags[execution_id] = {
            'task_id': task_id, 'robot_id': robot_id, 'since': self.clock(),
            'dependents': dependents, 'first_true_s': None, 'at_gate': None, 'checks': 0,
        }

    # 정지 진단 진행: 처음 참이 된 시각(도착 결과 처리 후 경과)과 뒤 단계가 열린 시점의 값을 기록한다.
    # 둘 다 정해지거나 진단 창이 끝나면 노트 1건을 남기고 끝낸다
    def _diagnose_stops(self):
        now = self.clock()

        for execution_id, diag in list(self.stop_diags.items()):
            value = self._stopped_after_arrival(diag['robot_id'], execution_id)
            diag['checks'] += 1
            elapsed = now - diag['since']
            if value is True and diag['first_true_s'] is None:
                diag['first_true_s'] = elapsed

            state = self.runtime.registry.states.get(diag['task_id'])
            opened = state is not None and any(
                state.steps[key].status != 'PENDING' for key in diag['dependents'])
            if opened and diag['at_gate'] is None:
                diag['at_gate'] = value

            finished = diag['first_true_s'] is not None and diag['at_gate'] is not None
            if finished or elapsed > self.stop_diag_window_s:
                del self.stop_diags[execution_id]
                self.note(diag['task_id'], 'STOPPED_AFTER_ARRIVAL_DIAG',
                          execution_id=execution_id, robot_id=diag['robot_id'],
                          first_true_after_s=diag['first_true_s'],
                          value_when_next_step_opened=diag['at_gate'], checks=diag['checks'])

    # D1 stopped_after_arrival 값(없거나 실패하면 None)
    def _stopped_after_arrival(self, robot_id, execution_id):
        client = self.clients.get(robot_id)
        check = getattr(client, 'stopped_after_arrival', None)
        if check is None:
            return None

        try:
            return bool(check(execution_id))
        except Exception:  # noqa: BLE001 - 진단 값일 뿐이다
            return None

    # A4 ActuationState 필드 → 형식 검사 → 그 로봇이 배정된 진행 중 작업에 관측 전달.
    # 거절이면 사유를 돌려준다(횟수만 센다, 20 Hz라 노트로 남기지 않음)
    def observe_actuation(self, fields, received_boottime_s, expected_robot):
        reason = actuation_rejection(fields, expected_robot)
        if reason is not None:
            self.actuation_rejected[reason] += 1
            return reason

        obs = actuation_observation(fields, received_boottime_s)
        for task_id, state in list(self.runtime.registry.states.items()):
            if state.assignment is None or expected_robot not in state.assignment.robots():
                continue
            if state.task_state in gm.TERMINAL_TASK_STATES:
                continue
            self.runtime.handle(task_id, ObservationReceived(obs))

        return None


# 개발 fixture 작업을 원장에 한 번만 넣는다(멱등). 이미 원장에 있는 작업은 admit·배정·시작을 다시 하지
# 않고, 원장 작업의 입력이 fixture와 다르면 FIXTURE_TASK_MISMATCH로 거부한다. start=False면 배정까지만
# 하고 시작은 호출자가 한다(live 노드는 D1 입력·Nav2 준비 뒤 시작). 돌려주는 값은
# {'admitted': [...], 'existing': [...]}
def admit_fixture_once(runtime, specs, assignments, start=True):
    admitted, existing = [], []

    for spec in specs:
        current = runtime.registry.states.get(spec.task_id)
        if current is not None:
            if current.spec != spec:
                raise gm.SpecError('FIXTURE_TASK_MISMATCH', spec.task_id)
            existing.append(spec.task_id)
            continue

        runtime.admit(spec)
        assignment = assignments.get(spec.task_id)
        if assignment is not None:
            runtime.handle(spec.task_id, AssignRoles(assignment))
            if start:
                runtime.handle(spec.task_id, StartTask())
        admitted.append(spec.task_id)

    return {'admitted': admitted, 'existing': existing}


# live 노드 설정 파일 키(정확히 이 키들). note는 "미검증 가정값" 등 출처 설명
LIVE_FILE_KEYS = ('fixture_id', 'note', 'catalog', 'tasks', 'assignments')


# live 노드 설정 사전 → (fixture_id, 카탈로그, 작업 목록, {작업 ID: 배정}). 작업에 steps가 없으면 표준 운반
# 계획을 쓴다. 작업 지도 revision은 카탈로그와 같아야 하고, 배정 로봇은 robot_ids 안이어야 한다
def parse_live_config(data, robot_ids):
    if not isinstance(data, dict) or set(data) != set(LIVE_FILE_KEYS):
        raise gm.SpecError('INVALID_SCHEMA', f'live 설정 키는 정확히 {LIVE_FILE_KEYS}')

    if type(data['note']) is not str or not data['note'].strip():
        raise gm.SpecError('INVALID_SCHEMA', 'note(값 출처 설명)가 필요하다')

    catalog = parse_catalog(data['catalog'])
    specs = []
    for raw in data['tasks']:
        task = dict(raw)
        task.setdefault('steps', standard_plan_dicts())
        spec = gm.parse_spec(task)
        if spec.map_revision != catalog.map_revision:
            raise gm.SpecError('MAP_REVISION_MISMATCH', spec.task_id)
        specs.append(spec)

    if not isinstance(data['assignments'], dict):
        raise gm.SpecError('INVALID_SCHEMA', 'assignments는 {task_id: 배정} 사전')

    task_ids = {spec.task_id for spec in specs}
    assignments = {}
    for task_id, raw in data['assignments'].items():
        if task_id not in task_ids:
            raise gm.SpecError('INVALID_SCHEMA', f'배정 대상 작업 없음: {task_id}')
        assignment = gm.parse_assignment(raw)
        for robot_id in assignment.robots():
            if robot_id not in robot_ids:
                raise gm.SpecError('ROBOT_NOT_CONFIGURED', robot_id)
        assignments[task_id] = assignment

    return data['fixture_id'], catalog, specs, assignments
