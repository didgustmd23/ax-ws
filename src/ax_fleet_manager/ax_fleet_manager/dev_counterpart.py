"""개발 모의 상대(A3·C4·D1 흉내): 모의 포트가 받은 요청에 수락·관측·결과를 돌려준다.

시험(test_d2_workflow_scenarios)에서 쓰던 MockCounterpart를 live 연결 노드도 쓰도록 패키지로 옮겼다.
여기서 내는 값은 모두 provenance=MOCK인 개발 흉내이며 실제 집기·적재·배치·정지·주행이 아니다.

- live_kinds에 든 관측 종류(예: ACTUATION)는 만들지 않는다. 혼합 모드에서 그 종류는 live 출처만 받으므로
  모의 값을 섞지 않는다(엔진도 PROVENANCE_REJECTED로 거르지만 처음부터 만들지 않는다).
- nav 포트를 None으로 주면 주행 요청에 응답하지 않는다(live D1이 주행 결과를 낸다).
- refresh(): 근거를 기다리는 작업(waiting_for_evidence)에만 마지막으로 낸 근거 묶음을 다시 낸다(실제 상태
  생산자의 주기 재발행 흉내). 엔진은 앞 단계 종료 뒤에 받은 관측만 근거로 쓰므로, 실제 시계(live 노드)에서는
  결과 직전에 한 번 낸 관측만으로 다음 단계 조건이 열리지 않는다. 호출 주기는 호출자가 정한다(live 노드 2 Hz).
  시험 시계(같은 시각)에서는 필요 없다.
"""
from . import group_model as gm
from .dev_fixtures import MockObservationSource
from .group_events import GoalResponse, ObservationReceived, StepResult

MOCK = gm.PROVENANCE_MOCK

# 단계별 모의 상대가 결과 전에 내는 관측(이름은 MockCounterpart.publish 참조)
EVIDENCE = {
    'src_nav_manipulator': ['stopped'], 'src_nav_transporter': ['stopped'],
    'src_lock_manipulator': ['stopped'], 'src_lock_transporter': ['stopped'],
    'load_pick_and_stow': ['stowed'], 'load_confirm': ['stowed'],
    'load_retract': ['stowed', 'released', 'retracted', 'stopped'],
    'src_unlock_manipulator': ['stowed', 'released', 'retracted', 'stopped'],
    'src_unlock_transporter': ['stowed', 'released', 'retracted', 'stopped'],
    'dst_nav_manipulator': ['stopped', 'stowed'], 'dst_nav_transporter': ['stopped', 'stowed'],
    'dst_lock_manipulator': ['stopped', 'stowed'], 'dst_lock_transporter': ['stopped', 'stowed'],
    'unload_place': ['placed'], 'unload_retract': ['placed', 'empty'],
    'unload_confirm_empty': ['empty', 'placed', 'released', 'retracted', 'stopped'],
    'dst_unlock_manipulator': ['empty', 'placed', 'released', 'retracted', 'stopped'],
    'dst_unlock_transporter': ['empty', 'placed', 'released', 'retracted', 'stopped'],
}
LOAD_RESULT = {'load_confirm': gm.LOAD_STOWED, 'unload_confirm_empty': gm.LOAD_EMPTY}


# 근거 대기 작업인지: 진행 중(RUNNING)·억제 없음이고 의도·전송·수락·미확정 단계가 없음. 엔진은 조건이 맞으면
# 그 사건에서 바로 의도(또는 COMPLETED)를 내므로, 이 상태는 다음 단계·완료 조건(근거)이 아직 안 맞은 상태다
def waiting_for_evidence(state):
    if state.task_state != gm.TASK_RUNNING or state.inhibit:
        return False

    busy = ('INTENDED', 'STAGING', 'RESERVED', 'SENT', 'ACCEPTED', 'UNCERTAIN')

    return not any(run.status in busy for run in state.steps.values())


class MockCounterpart:
    """모의 A3·D1 상대: 받은 요청에 수락·관측·결과를 돌려준다."""

    # runtime과 포트를 연결한다. nav가 None이면 주행 요청에 응답하지 않는다.
    # live_kinds에 든 관측 종류는 만들지 않는다
    def __init__(self, runtime, local, nav, clk, live_kinds=()):
        self.runtime = runtime
        self.ports = tuple(port for port in (local, nav) if port is not None)
        self.clock = clk
        self.done = set()
        self.source = MockObservationSource('d2_mock_counterpart')
        self.overrides = {}
        self.live_kinds = tuple(live_kinds)
        # 작업별 마지막으로 낸 근거 이름 묶음(refresh가 다시 낸다)
        self.latest = {}

    # 작업의 배정 로봇·물체로 관측을 낸다(live로 연 종류는 건너뜀)
    def publish(self, task_id, names):
        self.latest[task_id] = tuple(names)
        state = self.runtime.registry.states[task_id]
        m, t = state.assignment.robots()
        obj = state.spec.object_id
        table = {
            'stopped': [('ACTUATION', m, gm.ACTUATION_STOPPED, ''),
                        ('ACTUATION', t, gm.ACTUATION_STOPPED, '')],
            'stowed': [('LOAD', t, gm.LOAD_STOWED, obj)],
            'empty': [('LOAD', t, gm.LOAD_EMPTY, obj)],
            'released': [('HOLD', m, gm.HOLD_RELEASED, obj)],
            'retracted': [('ARM_RETRACTED', m, 1, '')],
            'placed': [('PLACEMENT', m, 1, obj)],
        }

        for name in names:
            for kind, robot, value, object_id in table[name]:
                if kind in self.live_kinds:
                    continue
                self.runtime.handle(task_id, ObservationReceived(self.source.make(
                    kind, robot, value, self.clock(), object_id=object_id)))

    # 아직 답하지 않은 요청에 응답한다. 한 번 호출로 지금 있는 요청만 처리한다.
    # limit를 주면 그 수만큼만 응답한다(live 노드: 한 콜백이 길어져 같은 실행기의 D1 입력 감시가 밀리지 않게)
    def respond(self, limit=None):
        pending = [r for port in self.ports for r in port.requests
                   if r['goal_uuid'] not in self.done]
        if limit is not None:
            pending = pending[:limit]

        for request in pending:
            self.done.add(request['goal_uuid'])
            task_id = request['fields']['execution']['task_id']
            key = request['step_key']
            outcome = self.overrides.get((task_id, key), gm.OUTCOME_SUCCEEDED)
            self._advance()
            self.runtime.handle(task_id, GoalResponse(request['goal_uuid'], True, MOCK))
            if outcome is None:
                continue
            self.publish(task_id, EVIDENCE[key])
            self.runtime.handle(task_id, StepResult(
                request['goal_uuid'], request['robot_id'], outcome, MOCK, '',
                gm.HOLD_RELEASED if key == 'load_retract' else 0, LOAD_RESULT.get(key, 0)))

        return len(pending)

    # 근거를 기다리는 작업에만 마지막 근거 묶음을 다시 낸다(종료 작업은 목록에서 뺀다). 낸 작업 수를 돌려준다
    def refresh(self):
        count = 0
        for task_id, names in list(self.latest.items()):
            state = self.runtime.registry.states.get(task_id)
            if state is None or state.task_state in gm.TERMINAL_TASK_STATES:
                del self.latest[task_id]
                continue
            if not waiting_for_evidence(state):
                continue
            self.publish(task_id, names)
            count += 1

        return count

    # 새 요청이 없을 때까지 응답한다
    def run(self, limit=100):
        for _ in range(limit):
            if not self.respond():
                return
        raise AssertionError('응답 반복 상한 초과')

    # 시험 시계(t 속성)가 있으면 0.02 s 진행한다. 실제 시계(노드)는 진행시키지 않는다
    def _advance(self):
        if hasattr(self.clock, 't'):
            self.clock.t += 0.02
