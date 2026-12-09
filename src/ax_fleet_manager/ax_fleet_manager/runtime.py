"""엔진·원장·포트를 잇는 실행 결합(개발 모의 전용).

순서: 평가 → 원장 기록(상태·의도) → 반영 → 실행 ID별 goal UUID 예약 기록 → 포트 전송.
원장 기록이 실패하면 반영·전송하지 않고 이 runtime을 고장 상태로 두어 새 명령을 막는다.
예약 뒤 중단·응답 실종은 미확정으로 남고 자동 재전송하지 않는다.

관측·Tick 판정 축약: 관측 사건(ObservationReceived)과 주기 사건(Tick)의 판정이 효과 없음·내용 보기
(content_view, last_sim_time_s 제외) 동일·evidence_used 불변이면 원장에 쓰지 않고 메모리에만 반영한다
(revision 유지). live A4 정지 관측(20 Hz)·주기 Tick마다 상태 전체를 쓰면 사건 이력(작업별 500건)이
밀려나기 때문이다. 다른 사건 종류는 대상이 아니다.
관측 버퍼는 원래 복원 때 버리는 값이고, 생략한 판정의 사유는 횟수만 메모리에 세고 처음 한 번 notes에 남긴다.
"""
import time
from collections import Counter
from dataclasses import asdict, is_dataclass, replace

from . import group_model as gm
from .group_events import (
    Decision, DispatchFailed, DispatchReserved, DispatchSent, GoalResponse, ObservationReceived,
    RouteStaging, StepResult, StoreFault, Tick,
)
from .group_machine import EngineLimits, content_view, mark_lock_reserved, restore_state
from .ports import PortError
from .registry import GroupRegistry
from .task_store import DispatchAlreadyReserved, StoreError


# 이 프로세스의 CLOCK_BOOTTIME과 sim time을 함께 읽는 기본 시계(sim은 호출자가 주입)
def boottime_s():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


# 사건을 원장 사건 기록용 사전으로 바꾼다
def _payload(event):
    if not is_dataclass(event):
        return {}

    data = asdict(event)
    return {k: (v if isinstance(v, (str, int, float, bool, type(None))) else str(v))
            for k, v in data.items()}


# 예약·전송 기록과 복원 상태를 맞춘다: 예약됐던 실행은 미확정(재전송 없음). 상태 기록 전에 멈춰
# 예약 표에만 남은 잠금 요청도 인계 상태를 UNKNOWN으로 둔다
def reconcile_dispatch_rows(state, rows):
    for row in rows:
        run = state.steps[row['step_key']]
        if (row['status'] in ('SUBMITTING', 'RESERVED', 'SENT')
                and run.status in ('INTENDED', 'UNCERTAIN')):
            run.status = 'UNCERTAIN'
            run.goal_uuid = row['goal_uuid'] or run.goal_uuid
            run.execution_id = row['execution_id']

        if row['goal_uuid']:
            mark_lock_reserved(state, row['step_key'])


# 원장 작업의 모드·live 허용 종류가 runtime 설정과 같은지. 다르면 STORE_MODE_MISMATCH로 거부한다
def check_store_mode(states, mode, live_kinds):
    for state in states:
        if state.mode != mode or tuple(state.live_kinds) != tuple(live_kinds):
            raise gm.SpecError('STORE_MODE_MISMATCH',
                               f'{state.spec.task_id}: {state.mode}{list(state.live_kinds)} '
                               f'!= {mode}{list(live_kinds)}')


# 원장 작업의 지도 revision이 runtime 카탈로그와 같은지. 다르면 STORE_MAP_REVISION_MISMATCH로 거부한다.
# 종료 작업도 포함한다(지도 revision이 바뀌면 새 원장으로 시작한다). 원장을 버리거나 고치지 않는다
def check_store_map_revision(states, map_revision):
    for state in states:
        if state.spec.map_revision != map_revision:
            raise gm.SpecError('STORE_MAP_REVISION_MISMATCH',
                               f'{state.spec.task_id}: {state.spec.map_revision} != {map_revision}')


# 원장 쓰기를 생략할 수 있는 사건 종류(관측·주기)
SKIPPABLE_EVENTS = (ObservationReceived, Tick)


# 원장 쓰기를 생략해도 되는 판정인지: 관측·Tick 사건이고, 효과가 없고, 내용 보기와 근거 요약이 같다
def observation_only(previous, event, decision):
    if not isinstance(event, SKIPPABLE_EVENTS) or decision.effects:
        return False

    after = decision.next_state

    return (content_view(after) == content_view(previous)
            and after.evidence_used == previous.evidence_used)


class GroupRuntime:
    """작업 모음 하나의 실행 결합. ports는 {'LOCAL_TASK': 포트, 'NAVIGATION': 포트}."""

    # 원장에서 상태를 복원하고(새 명령 차단) 포트·시계를 연결한다. 원장 작업의 모드·live 허용 종류·
    # 지도 revision이 이 runtime과 다르면 아무것도 쓰지 않고 거부한다(모의 원장을 혼합 모드로,
    # 이전 지도 revision 원장을 새 카탈로그로 열지 않는다)
    def __init__(self, store, ports, clock, map_revision, locations,
                 mode=gm.MODE_DEVELOPMENT_MOCK, max_tasks=64, live_kinds=(),
                 limits=EngineLimits()):
        self.store = store
        self.ports = ports
        self.clock = clock
        self.registry = GroupRegistry(map_revision, locations, max_tasks=max_tasks, mode=mode,
                                      live_kinds=live_kinds, limits=limits)
        self.fault = None
        self.notes = []
        self.navigation_routes = {}
        # 관측·Tick 판정 축약으로 원장 쓰기를 생략한 횟수와 그 판정 사유별 횟수((작업, 사유) → 횟수)
        self.skipped_observation_writes = 0
        self.skipped_observation_reasons = Counter()

        states = store.load_states()
        check_store_mode(states, self.registry.mode, self.registry.live_kinds)
        check_store_map_revision(states, self.registry.map_revision)

        # 복원 상태(관측 폐기·진행 중 단계 미확정·RESTORED_UNRECONCILED)를 먼저 원장에 남긴다
        for state in states:
            restored = restore_state(state)
            self._reconcile_dispatch_rows(restored)
            store.record_decision(state.spec.task_id, state.revision, Decision(restored),
                                  'Restore', {'previous_revision': state.revision})
            self.registry.commit(state.spec.task_id, restored)

    # 원장의 예약·전송 기록과 복원 상태를 맞춘다
    def _reconcile_dispatch_rows(self, state):
        reconcile_dispatch_rows(state, self.store.dispatch_rows(state.spec.task_id))

    # 새 작업 수용: 검사 → 원장 기록 → 등록
    def admit(self, spec):
        if self.fault:
            raise StoreError(f'원장 고장으로 새 작업 거부: {self.fault}')

        self.registry.check_admission(spec)
        state = gm.new_group_state(spec, self.registry.mode, self.registry.live_kinds)
        self.store.create_task(state)
        self.registry.commit(spec.task_id, state)

        return state

    # 원장 고장: 메모리 상태에 차단을 남기고 이후 모든 전송을 막는다(원장에는 쓰지 못할 수 있음)
    def _enter_fault(self, task_id, reason):
        self.fault = reason
        decision = self.registry.evaluate(task_id, StoreFault(reason), self.clock())
        self.registry.commit(task_id, decision.next_state)
        self.notes.append(('STORE_FAULT', task_id, reason))

        return decision.next_state

    # 사건 하나 처리. 원장 기록이 끝난 판정만 반영·전송한다
    def handle(self, task_id, event):
        if self.fault:
            state = self.registry.states[task_id]
            return Decision(state, (), ('RUNTIME_STORE_FAULT',))

        now = self.clock()
        previous = self.registry.states[task_id]
        decision = self.registry.evaluate(task_id, event, now)

        if observation_only(previous, event, decision):
            return self._commit_without_store(task_id, previous, decision)

        try:
            self.store.record_decision(task_id, previous.revision, decision,
                                       type(event).__name__, _payload(event))
        except StoreError as error:
            state = self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return Decision(state, (), decision.reasons + ('STORE_WRITE_FAILED',))

        self.registry.commit(task_id, decision.next_state)
        self._record_result(event, decision)

        for intent in decision.effects:
            self._execute(task_id, intent)

        return decision

    # 원장에 쓰지 않는 관측·Tick 판정: 메모리에만 반영하고 revision은 원장 값(직전 값)을 유지한다.
    # 다음에 원장에 쓰는 판정의 expected_revision이 원장과 맞아야 하기 때문이다
    def _commit_without_store(self, task_id, previous, decision):
        state = replace(decision.next_state, revision=previous.revision)
        self.registry.commit(task_id, state)
        self.skipped_observation_writes += 1

        for reason in decision.reasons:
            key = (task_id, reason)
            if not self.skipped_observation_reasons[key]:
                self.notes.append(('OBSERVATION_REASON_NOT_STORED', task_id, reason))
            self.skipped_observation_reasons[key] += 1

        return Decision(state, (), decision.reasons)

    # 결과·수락 사건은 실행 기록 표에도 남긴다(goal UUID 결합 근거)
    def _record_result(self, event, decision):
        if not isinstance(event, (StepResult, GoalResponse)):
            return

        for run in decision.next_state.steps.values():
            if run.goal_uuid != event.goal_uuid or not run.execution_id:
                continue
            try:
                result = _payload(event) if isinstance(event, StepResult) else None
                self.store.update_dispatch(run.execution_id, run.status, result)
            except StoreError as error:
                self._enter_fault(decision.next_state.spec.task_id,
                                  f'STORE_WRITE_FAILED:{error}')

    # 의도 하나 실행: 예약 기록 → 전송. 미지원 포트·고장이면 보내지 않는다
    def _execute(self, task_id, intent):
        if self.fault:
            return

        port = self.ports.get('LOCAL_TASK' if intent.kind == 'CANCEL' else intent.kind)
        mode = self.registry.mode
        live_kinds = self.registry.live_kinds

        if intent.kind == 'CANCEL':
            if intent.operation == 'NAVIGATE_TO':
                route = self.navigation_routes.get(intent.execution['execution_id'])
                if route:
                    route[3].abort('D3_ROUTE_CANCELED')
                    return
                port = self.ports.get('NAVIGATION')
            try:
                if port is None or not port.supported(mode, live_kinds):
                    raise PortError('PORT_UNSUPPORTED', uncertain=False)
                port.cancel(intent)
            except PortError as error:
                self.notes.append(('CANCEL_NOT_SENT', intent.step_key, error.reason))
            return

        execution_id = intent.execution['execution_id']
        if port is None or not port.supported(mode, live_kinds):
            self.handle(task_id, DispatchFailed(execution_id, False, 'PORT_UNSUPPORTED'))
            return

        # 같은 판정의 앞선 의도가 실패·미확정이 되었으면 남은 의도도 보내지 않는다
        state = self.registry.states[task_id]
        run = state.steps[intent.step_key]
        if state.inhibit or state.hold_ids or state.cancel_requested or run.status != 'INTENDED':
            if run.status == 'INTENDED':
                self.handle(task_id, DispatchFailed(execution_id, False, 'BLOCKED_BEFORE_SEND'))
            return

        # 주행은 D1이 goal UUID를 만든다(execution_id 결합). 로컬 작업은 D2가 먼저 예약한다
        if getattr(port, 'generates_goal_uuid', False):
            self._submit_navigation(task_id, intent, port)
            return

        try:
            goal_uuid = self.store.reserve_dispatch(execution_id)
        except DispatchAlreadyReserved as error:
            self.notes.append(('ALREADY_RESERVED_NOT_RESENT', execution_id, str(error)))
            return
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        self.handle(task_id, DispatchReserved(execution_id, goal_uuid))
        if self.fault:
            return

        try:
            port.dispatch(intent, goal_uuid)
        except PortError as error:
            status = 'UNCERTAIN' if error.uncertain else 'NOT_SENT'
            try:
                self.store.update_dispatch(execution_id, status)
            except StoreError as store_error:
                self._enter_fault(task_id, f'STORE_WRITE_FAILED:{store_error}')
                return
            self.handle(task_id, DispatchFailed(execution_id, error.uncertain, error.reason))
            return

        try:
            self.store.update_dispatch(execution_id, 'SENT')
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        self.handle(task_id, DispatchSent(execution_id))

    # 주행 전송: SUBMITTING 기록 → D1 submit(같은 execution_id) → D1 goal UUID 기록 → 상태 반영.
    # D2는 주행 UUID를 만들지 않는다. UUID 기록 전에 멈추면 재시작에서 재전송 없이 미확정으로 남는다
    def _submit_navigation(self, task_id, intent, port):
        execution_id = intent.execution['execution_id']

        if any(pending.robot_id == intent.robot_id for _, pending, _, _ in self.navigation_routes.values()):
            self.handle(task_id, DispatchFailed(execution_id, False, 'D3_ROBOT_ROUTE_BUSY'))
            return

        try:
            self.store.begin_submit(execution_id)
        except DispatchAlreadyReserved as error:
            self.notes.append(('ALREADY_SUBMITTED_NOT_RESENT', execution_id, str(error)))
            return
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        prepare = getattr(port, 'prepare_route', None)
        try:
            route = prepare(intent) if prepare else None
        except PortError as error:
            self._navigation_failed(task_id, execution_id, error.uncertain, error.reason)
            return
        if route is not None:
            self.handle(task_id, RouteStaging(execution_id))
            if not self.fault:
                self.navigation_routes[execution_id] = (task_id, intent, port, route)
            else:
                route.close()
            return
        self._send_final_navigation(task_id, intent, port)

    def poll_navigation_routes(self):
        """Complete staged passages before committing the final D1 goal UUID."""
        for execution_id, (task_id, intent, port, route) in tuple(self.navigation_routes.items()):
            state = self.registry.states[task_id]
            run = state.steps[intent.step_key]
            assignment = state.assignment
            allowed = not (self.fault or state.inhibit or state.cancel_requested or state.hold_ids)
            allowed = (allowed and run.status == 'STAGING' and assignment is not None
                       and assignment.assignment_id == intent.execution['assignment_id']
                       and assignment.assignment_generation == intent.execution['assignment_generation'])
            if not allowed:
                route.abort('D3_ROUTE_NO_LONGER_AUTHORIZED')
            phase = route.advance()
            if phase not in ('ready', 'failed'):
                continue
            del self.navigation_routes[execution_id]
            route.close()
            if phase == 'ready' and allowed:
                self._send_final_navigation(task_id, intent, port)
            elif not self.fault:
                self._navigation_failed(task_id, execution_id, True, route.failure or 'D3_ROUTE_FAILED')

    def _navigation_failed(self, task_id, execution_id, uncertain, reason):
        try:
            self.store.update_dispatch(execution_id, 'UNCERTAIN' if uncertain else 'NOT_SENT')
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return
        self.handle(task_id, DispatchFailed(execution_id, uncertain, reason))

    def _send_final_navigation(self, task_id, intent, port):
        execution_id = intent.execution['execution_id']
        try:
            goal_uuid = port.dispatch(intent, None)
        except PortError as error:
            self._navigation_failed(task_id, execution_id, error.uncertain, error.reason)
            return

        # D1이 UUID를 돌려주지 않으면 보냈는지 알 수 없다(미확정)
        try:
            self.store.record_submitted(execution_id, goal_uuid)
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        self.handle(task_id, DispatchReserved(execution_id, goal_uuid))
        if self.fault:
            return

        try:
            self.store.update_dispatch(execution_id, 'SENT')
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        self.handle(task_id, DispatchSent(execution_id))

    # 현재 작업 상태 목록
    def states(self):
        return list(self.registry.states.values())
