"""D2 live 연결 결합(live_bridge)·관측 전용 판정 축약·A4 형식 검사·submit 예외 분류 단위 시험.

실제 D1 실행 원장 모듈(src/ax_navigation/scripts/navigation_execution.py)을 수정 없이 읽어 쓰고,
Nav2·ROS는 쓰지 않는다. 조작·적재·배치·팔 후퇴·로컬 작업은 모의(MockCounterpart)다.
실행: .venv/bin/python -m pytest -q -p no:launch_testing -p no:launch_ros \
      tools/tests/test_d2_live_bridge.py
"""
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'ax_fleet_manager'))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from ax_fleet_manager import group_model as gm  # noqa: E402
from ax_fleet_manager.dev_counterpart import MockCounterpart  # noqa: E402
from ax_fleet_manager.dev_fixtures import (  # noqa: E402
    MockObservationSource, catalog_dict, make_assignment, make_spec,
)
from ax_fleet_manager.group_events import (  # noqa: E402
    CancelRequested, GoalResponse, ObservationReceived, StepResult, Tick,
)
from ax_fleet_manager.group_machine import EngineLimits  # noqa: E402
from ax_fleet_manager.inventory import parse_catalog  # noqa: E402
from ax_fleet_manager.live_adapters import (  # noqa: E402
    D1NavigationPort, WaitingInput, actuation_fields, actuation_rejection,
)
from ax_fleet_manager.live_bridge import (  # noqa: E402
    LiveBridge, admit_fixture_once, d1_events, parse_live_config,
)
from ax_fleet_manager.ports import MockLocalTaskPort, PortError  # noqa: E402
from ax_fleet_manager.runtime import GroupRuntime  # noqa: E402
from ax_fleet_manager.task_store import TaskStore  # noqa: E402
from test_d2_workflow_scenarios import Clock  # noqa: E402

MIXED = gm.MODE_DEVELOPMENT_MIXED
LIVE_KINDS = ('ACTUATION', 'NAVIGATION')
LIVE = gm.PROVENANCE_LIVE
MOCK = gm.PROVENANCE_MOCK
ROBOTS = ('robot_1', 'robot_2', 'robot_3', 'robot_4')
CATALOG = parse_catalog(catalog_dict({'station_src': 'STATION', 'station_dst': 'STATION'}))
NAV_KEYS = ('src_nav_manipulator', 'src_nav_transporter', 'dst_nav_manipulator',
            'dst_nav_transporter')


# 실제 D1 실행 원장 모듈(수정 없이 읽기만). D1 폴더에 바이트코드 캐시를 쓰지 않는다
def load_d1_execution():
    path = ROOT / 'src' / 'ax_navigation' / 'scripts' / 'navigation_execution.py'
    spec = importlib.util.spec_from_file_location('d1_navigation_execution_live', path)
    module = importlib.util.module_from_spec(spec)
    previous = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    try:
        spec.loader.exec_module(module)
    finally:
        sys.dont_write_bytecode = previous

    return module


D1 = load_d1_execution()


class StagedRoute:
    def __init__(self):
        self.phase = 'approaching'
        self.failure = ''
        self.closed = False

    def abort(self, reason):
        self.failure = self.failure or reason

    def advance(self):
        return self.phase

    def close(self):
        self.closed = True


def setup_staged_route(tmp_path):
    world = World(tmp_path)
    staged = StagedRoute()
    world.nav.corridor_router = SimpleNamespace(
        prepare=lambda client, _intent, _pose: staged if client.robot == 'robot_1' else None)
    world.begin('staged_task', 'staged_box', 'robot_1', 'robot_2')
    return world, staged


def test_final_d1_goal_waits_for_completed_staging(tmp_path):
    world, staged = setup_staged_route(tmp_path)
    try:
        run = world.runtime.registry.states['staged_task'].steps['src_nav_manipulator']
        assert run.status == 'STAGING' and not run.goal_uuid
        assert world.store.dispatch_row(run.execution_id)['status'] == 'SUBMITTING'
        world.runtime.poll_navigation_routes()
        assert not world.clients['robot_1'].sent
        staged.phase = 'ready'
        world.runtime.poll_navigation_routes()
        state = world.runtime.registry.states['staged_task'].steps['src_nav_manipulator']
        assert staged.closed and state.status == 'SENT'
        assert world.clients['robot_1'].sent == [run.execution_id]
        assert state.goal_uuid == world.clients['robot_1'].get_execution(run.execution_id)['goal_uuid']
    finally:
        world.close()


def test_cancel_during_staging_never_sends_final_goal(tmp_path):
    world, staged = setup_staged_route(tmp_path)
    try:
        world.runtime.handle('staged_task', CancelRequested())
        assert staged.failure == 'D3_ROUTE_CANCELED'
        world.runtime.poll_navigation_routes()
        assert not staged.closed and not world.clients['robot_1'].sent
        staged.phase = 'failed'
        world.runtime.poll_navigation_routes()
        run = world.runtime.registry.states['staged_task'].steps['src_nav_manipulator']
        assert staged.closed and run.status == 'UNCERTAIN'
        assert not world.clients['robot_1'].sent
    finally:
        world.close()


def test_restart_during_staging_inhibits_final_goal_without_resend(tmp_path):
    world, _ = setup_staged_route(tmp_path)
    restarted = world.restart()
    try:
        restored = restarted.runtime.registry.states['staged_task']
        assert restored.steps['src_nav_manipulator'].status == 'UNCERTAIN'
        assert restored.inhibit and not restarted.runtime.navigation_routes
        restarted.runtime.poll_navigation_routes()
        assert not restarted.clients['robot_1'].sent
    finally:
        restarted.close()


def test_default_live_fixture_uses_rev3_wait_locations_and_execution_ids():
    path = ROOT / 'src' / 'ax_fleet_manager' / 'config' / 'dev_live.json'
    _, catalog, specs, _ = parse_live_config(json.loads(path.read_text(encoding='utf-8')), ROBOTS)

    assert catalog.map_revision == 3
    assert all(spec.map_revision == 3 and spec.root_execution_id.endswith('_rev3') for spec in specs)
    for station, wait_id in (('station_src', 'wait_src'), ('station_dst', 'wait_dst')):
        assert catalog.get(station)['wait_location_id'] == wait_id
        assert catalog.get(station + '_b')['wait_location_id'] == wait_id
        wait = catalog.get(wait_id)
        assert wait['purpose'] == 'WAIT'
        assert set(wait['stop_poses']) == {'MANIPULATOR', 'TRANSPORTER'}


def test_wait_destination_uses_d1_wait_validation_and_current_inventory():
    wait_catalog = parse_catalog(catalog_dict({'wait_src': 'WAIT'}, map_revision=3))
    intent = SimpleNamespace(
        robot_id='robot_2', step_key='src_nav_transporter',
        args=dict(location_id='wait_src', map_revision=3, location_revision=1),
        execution=dict(execution_id='wait-execution', assignment_id='assignment',
                       assignment_generation=1))
    footprint = [[-0.2, -0.2], [0.2, -0.2], [0.2, 0.2], [-0.2, 0.2]]
    ros_now = SimpleNamespace(nanoseconds=10**9)
    regions = {'map_revision': 3}
    waiting = WaitingInput(lambda: ros_now, regions, {'robot_2': {'footprint_xy_m': footprint}})
    calls = []

    def submit_waiting(location, **kwargs):
        calls.append((location, kwargs))
        return {'goal_uuid': 'd1-wait-uuid'}

    client = SimpleNamespace(submit_waiting=submit_waiting)
    port = D1NavigationPort({'robot_2': client}, wait_catalog, enabled=True, waiting_input=waiting)
    location = SimpleNamespace(location_id='wait_src')
    meta = SimpleNamespace(source_id='d2_dev_intake', schema_version=1, source_session_id='intake',
                           revision=2, valid=True,
                           header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)))
    message = SimpleNamespace(meta=meta, map_revision=3, locations=[location])
    with pytest.raises(PortError, match='WAIT_INVENTORY_UNAVAILABLE'):
        port.dispatch(intent)
    waiting.observe(message)
    waiting.observe(SimpleNamespace(meta=SimpleNamespace(**(vars(meta) | {'revision': 1})),
                                    map_revision=2, locations=[]))
    assert port.dispatch(intent) == 'd1-wait-uuid'
    assert calls == [(location, dict(**intent.execution, map_revision=3, location_revision=1,
                                    role='TRANSPORTER', regions=regions, footprint=footprint))]
    ros_now.nanoseconds = 5 * 10**9
    with pytest.raises(PortError, match='WAIT_INVENTORY_STALE'):
        port.dispatch(intent)
    assert len(calls) == 1


def test_catalog_keeps_both_wait_pose_tolerances():
    raw = catalog_dict({'wait_src': 'WAIT'})
    pose = raw['locations']['wait_src']['stop_poses']['TRANSPORTER']
    pose.update(position_tolerance_m=0.02, yaw_tolerance_rad=0.1)
    catalog = parse_catalog(raw)
    assert catalog.get('wait_src')['stop_poses']['TRANSPORTER'] == pose

    pose.pop('yaw_tolerance_rad')
    with pytest.raises(gm.SpecError, match='yaw_tolerance_rad'):
        parse_catalog(raw)


class FakeFuture:
    """reconcile 응답 흉내. complete()가 D1 콜백처럼 원장을 먼저 고친 뒤 done이 된다."""

    # 아직 응답 없음
    def __init__(self):
        self._done = False

    # 완료 여부
    def done(self):
        return self._done

    # 응답 도착: action(원장 갱신)을 실행한 뒤 완료로 둔다
    def complete(self, action=None):
        if action is not None:
            action()
        self._done = True


class FakeLiveD1:
    """NavigationClient 공개 API(submit·cancel·get_execution·reconcile·stopped_after_arrival) 흉내.

    원장·상태기계는 실제 D1 ExecutionLedger·NavigationExecution이다. Nav2 Action은 없다.
    """

    # 로봇별 D1 원장 파일
    def __init__(self, path, robot):
        self.ledger = D1.ExecutionLedger(path)
        self.manager = D1.NavigationExecution(self.ledger)
        self.robot = robot
        self.sent = []
        self.cancels = []
        self.futures = []
        self.reconcile_error = None
        self.stopped = False
        self.send_error = None

    # NavigationClient.submit 시그니처. send_error가 있으면 전송 단계에서 실패한다(행은 UNKNOWN)
    def submit(self, *, execution_id, assignment_id, assignment_generation, x, y, yaw):
        return self.manager.submit(self._send, execution_id=execution_id, robot=self.robot,
                                   assignment_id=assignment_id,
                                   assignment_generation=assignment_generation, x=x, y=y, yaw=yaw)

    # 전송 흉내
    def _send(self, row):
        if self.send_error is not None:
            raise self.send_error
        self.sent.append(row['execution_id'])

    # 취소 요청 기록
    def cancel(self, execution_id):
        self.cancels.append(execution_id)

    # 이 로봇의 원장 행
    def get_execution(self, execution_id):
        row = self.ledger.get(execution_id)
        return row if row is not None and row['robot'] == self.robot else None

    # GetResult 요청 흉내(응답은 시험이 complete로 낸다)
    def reconcile(self, execution_id):
        if self.reconcile_error is not None:
            raise self.reconcile_error
        future = FakeFuture()
        self.futures.append((execution_id, future))
        return future

    # 진단 값
    def stopped_after_arrival(self, execution_id):
        return self.stopped

    # 시험 조작: Nav2 수락
    def accept(self, execution_id):
        self.manager.accepted(execution_id, True)

    # 시험 조작: Nav2 종료 결과(4 성공, 5 취소, 6 중단)
    def finish(self, execution_id, status=4):
        self.manager.result(execution_id, status)

    # 원장 닫기
    def close(self):
        self.ledger.close()


class World:
    """혼합 모드 runtime + D1 흉내 4대 + 모의 로컬 작업 + LiveBridge."""

    # 원장·포트·결합 준비
    def __init__(self, tmp_path, d2_name='d2.sqlite', clients=None, limits=None):
        tmp_path.mkdir(parents=True, exist_ok=True)
        self.tmp_path = tmp_path
        self.clk = Clock()
        self.clients = clients or {
            robot: FakeLiveD1(str(tmp_path / f'{robot}.sqlite'), robot) for robot in ROBOTS}
        self.local = MockLocalTaskPort('live_test')
        self.nav = D1NavigationPort(self.clients, CATALOG, enabled=True)
        self.store = TaskStore(str(tmp_path / d2_name))
        self.runtime = GroupRuntime(
            self.store, {'LOCAL_TASK': self.local, 'NAVIGATION': self.nav}, self.clk,
            map_revision=CATALOG.map_revision, locations=CATALOG.revisions(), mode=MIXED,
            live_kinds=LIVE_KINDS, limits=limits or EngineLimits())
        self.mock = MockCounterpart(self.runtime, self.local, None, self.clk,
                                    live_kinds=LIVE_KINDS)
        self.bridge = LiveBridge(self.runtime, self.clients, clock=lambda: self.clk.t)
        self.revisions = {}

    # 작업 수용·배정·시작
    def begin(self, task_id, object_id, manipulator, transporter):
        admit_fixture_once(self.runtime, [make_spec(task_id, object_id)],
                           {task_id: make_assignment(manipulator, transporter)})

    # 시각 진행
    def wait(self, seconds):
        self.clk.t += seconds

    # A4 정지 상태 메시지 필드(Schema 2, a4_safety_gate). revision은 로봇마다 1씩 증가
    def actuation(self, robot, state=gm.ACTUATION_STOPPED, **meta):
        revision = self.revisions.get(robot, 0) + 1
        self.revisions[robot] = revision
        base = {'schema_version': 2, 'source_id': 'a4_safety_gate',
                'source_session_id': f'a4_{robot}', 'revision': revision, 'valid': True,
                'stamp_s': self.clk.t}
        base.update(meta)

        return {'robot_id': robot, 'state': state, 'drive_allowed': False,
                'arm_allowed': False, 'meta': base}

    # 모든 로봇의 정지 관측 1회 전달
    def stop_all(self):
        for robot in ROBOTS:
            self.bridge.observe_actuation(self.actuation(robot), self.clk.t, robot)

    # 각 D1 흉내에서 수락 전 주행은 수락, 수락된 주행은 도착(status 4)으로 끝낸다
    def drive_all(self):
        for client in self.clients.values():
            for execution_id in list(client.sent):
                row = client.get_execution(execution_id)
                if row['state'] == 'SENDING':
                    client.accept(execution_id)
                if client.get_execution(execution_id)['state'] == 'ACTIVE':
                    client.finish(execution_id, 4)

    # 한 바퀴: D1 주행 진행 → polling → 정지 관측 → 모의 로컬 작업 응답
    def cycle(self):
        self.wait(0.05)
        self.drive_all()
        self.wait(0.05)
        self.bridge.poll()
        self.wait(0.01)
        self.stop_all()
        self.mock.respond()

    # 작업 상태
    def state(self, task_id):
        return self.runtime.registry.states[task_id]

    def close(self):
        self.store.close()
        for client in self.clients.values():
            client.close()

    # 재시작: D2 원장과 D1 흉내를 닫고 같은 파일로 다시 연다
    def restart(self):
        self.close()
        clients = {robot: FakeLiveD1(str(self.tmp_path / f'{robot}.sqlite'), robot)
                   for robot in ROBOTS}
        world = World(self.tmp_path, clients=clients)
        world.clk.t = self.clk.t + 1.0

        return world


# 1. D1 행 → 사건: ACTIVE를 건너뛴 종료도 수락 → 결과 순서, 거절은 결과만, UNKNOWN은 미확정
@pytest.mark.parametrize('state, accept_pending, expected', [
    ('PREPARED', True, []),
    ('SENDING', True, []),
    ('ACTIVE', True, ['GoalResponse']),
    ('ACTIVE', False, []),
    ('CANCEL_REQUESTED', True, ['GoalResponse']),
    ('ARRIVED', True, ['GoalResponse', ('StepResult', gm.OUTCOME_SUCCEEDED)]),
    ('ARRIVED', False, [('StepResult', gm.OUTCOME_SUCCEEDED)]),
    ('CANCELED', True, ['GoalResponse', ('StepResult', gm.OUTCOME_CANCELED)]),
    ('ABORTED', True, ['GoalResponse', ('StepResult', gm.OUTCOME_FAILED)]),
    ('REJECTED', True, [('StepResult', gm.OUTCOME_FAILED)]),
    ('UNKNOWN', True, [('StepResult', gm.OUTCOME_UNCERTAIN)]),
])
def test_d1_events_mapping(state, accept_pending, expected):
    row = {'execution_id': 'e1', 'goal_uuid': 'g1', 'state': state, 'detail': 'NAV2_STATUS_x'}
    events = d1_events(row, 'robot_1', accept_pending)

    summary = [type(e).__name__ if isinstance(e, GoalResponse)
               else (type(e).__name__, e.outcome) for e in events]
    assert summary == expected
    for event in events:
        assert event.provenance == LIVE and event.goal_uuid == 'g1'
        if isinstance(event, GoalResponse):
            assert event.accepted is True
        else:
            assert event.execution_id == 'e1' and event.error_code == 'NAV2_STATUS_x'


# 이미 미확정인 단계에 UNKNOWN은 넘기지 않는다(뒤의 재대조 결과를 기록하기 위해)
def test_d1_events_unknown_on_uncertain_step_is_skipped():
    row = {'execution_id': 'e1', 'goal_uuid': 'g1', 'state': 'UNKNOWN', 'detail': ''}
    assert d1_events(row, 'robot_1', False, step_uncertain=True) == []
    arrived = d1_events(dict(row, state='ARRIVED'), 'robot_1', False, step_uncertain=True)
    assert [e.outcome for e in arrived] == [gm.OUTCOME_SUCCEEDED]


# 2. 혼합 모드 2작업(robot_1·2, robot_3·4)이 live 주행·live 정지 + 모의 조작으로 COMPLETED.
# 근거 요약은 주행·정지만 LIVE, 나머지 MOCK. 관측 전용 판정은 원장에 쓰지 않는다
def test_two_tasks_four_robots_complete_with_live_navigation(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    world.begin('task_b', 'box_b', 'robot_3', 'robot_4')

    for _ in range(60):
        world.cycle()
        if all(world.state(t).task_state == gm.TASK_COMPLETED for t in ('task_a', 'task_b')):
            break

    for task_id in ('task_a', 'task_b'):
        state = world.state(task_id)
        assert state.task_state == gm.TASK_COMPLETED, (task_id, state.inhibit)
        used = dict(state.evidence_used)
        assert ('ACTUATION', LIVE) in state.evidence_used
        assert ('NAVIGATION', LIVE) in state.evidence_used
        assert ('ACTUATION', MOCK) not in state.evidence_used
        assert ('NAVIGATION', MOCK) not in state.evidence_used
        assert used['LOCAL_TASK'] == MOCK and used['LOAD'] == MOCK
        for key in NAV_KEYS:
            run = state.steps[key]
            assert run.status == 'SUCCEEDED' and run.result_provenance == LIVE
            assert run.accepted_boottime_s > 0.0
        completed = [p for k, p in world.store.events(task_id) if k == 'Completed']
        assert len(completed) == 1 and ['NAVIGATION', LIVE] in completed[0]['evidence_used']

    # D1 전송은 주행 단계마다 정확히 1회(robot별 2회), 로봇 짝이 섞이지 않는다
    assert {r: len(c.sent) for r, c in world.clients.items()} == {r: 2 for r in ROBOTS}
    for robot, client in world.clients.items():
        for execution_id in client.sent:
            assert client.get_execution(execution_id)['state'] == 'ARRIVED'

    # 4대 정지 관측(매 바퀴)의 대부분은 원장에 쓰지 않았다
    assert world.runtime.skipped_observation_writes > 0
    assert world.runtime.fault is None


# 3. polling 사이 D1이 ACTIVE를 건너뛰고 ARRIVED가 돼도 수락(ACCEPTED 시각) → 성공 순서
def test_poll_skipped_active_still_accepts_then_succeeds(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    client = world.clients['robot_1']
    execution_id = client.sent[0]
    client.accept(execution_id)
    client.finish(execution_id, 4)

    world.wait(0.1)
    world.bridge.poll()
    run = world.state('task_a').steps['src_nav_manipulator']
    assert run.status == 'SUCCEEDED' and run.outcome == gm.OUTCOME_SUCCEEDED
    assert run.accepted_boottime_s == pytest.approx(world.clk.t)
    kinds = [k for k, _ in world.store.events('task_a')]
    assert kinds[-2:] == ['GoalResponse', 'StepResult']


# 4. 같은 D1 상태는 다시 사건으로 만들지 않는다(원장 사건 수 불변)
def test_poll_dedupes_same_state(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    world.clients['robot_1'].accept(world.clients['robot_1'].sent[0])

    world.bridge.poll()
    count = len(world.store.events('task_a'))
    assert world.state('task_a').steps['src_nav_manipulator'].status == 'ACCEPTED'
    for _ in range(5):
        world.bridge.poll()
    assert len(world.store.events('task_a')) == count


# 엔진이 사건을 소비하지 못해도(runtime 고장으로 단계가 그대로) 같은 D1 상태를 반복 전달하지 않는다
def test_poll_dedupes_when_engine_does_not_consume(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    client = world.clients['robot_1']
    client.accept(client.sent[0])
    client.finish(client.sent[0], 4)
    world.runtime.fault = 'TEST_FAULT'
    calls = []
    handle = world.runtime.handle
    world.runtime.handle = lambda task_id, event: calls.append(type(event).__name__) or handle(
        task_id, event)

    for _ in range(5):
        world.bridge.poll()
    assert calls == ['GoalResponse', 'StepResult']


# 5. D1 거절·중단·취소는 D2 실패·취소로 넘어가 작업을 차단한다(D2 취소 요청이 없으면 차단)
@pytest.mark.parametrize('action, status, inhibit', [
    ('reject', 'FAILED', 'STEP_FAILED'),
    ('abort', 'FAILED', 'STEP_FAILED'),
    ('cancel', 'CANCELED', 'STEP_CANCELED'),
])
def test_d1_failures_block_task(tmp_path, action, status, inhibit):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    client = world.clients['robot_1']
    execution_id = client.sent[0]
    if action == 'reject':
        client.manager.accepted(execution_id, False)
    else:
        client.accept(execution_id)
        client.finish(execution_id, 6 if action == 'abort' else 5)

    world.bridge.poll()
    state = world.state('task_a')
    assert state.steps['src_nav_manipulator'].status == status
    assert inhibit in state.inhibit


# 6. submit 예외 분류: D1 원장 행이 없으면(예약 전 거절) 확정 미전송, 행이 남으면(전송 실패) 미확정
def test_submit_exception_classified_by_d1_row(tmp_path):
    held = World(tmp_path / 'held')
    held.clients['robot_1'].ledger.hold('robot_1', 'old_exec', 'TEST_HOLD')
    held.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    run = held.state('task_a').steps['src_nav_manipulator']
    assert run.status == 'NOT_SENT' and 'DISPATCH_FAILED' in held.state('task_a').inhibit
    reasons = [r for _, payload in held.store.events('task_a')
               for r in payload.get('reasons', [])]
    assert 'D1_SUBMIT_REJECTED:ValueError' in reasons
    assert held.clients['robot_1'].sent == []

    failing = World(tmp_path / 'send')
    failing.clients['robot_1'].send_error = RuntimeError('transport down')
    failing.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    run = failing.state('task_a').steps['src_nav_manipulator']
    assert run.status == 'UNCERTAIN' and 'DISPATCH_UNCERTAIN' in failing.state('task_a').inhibit
    execution_id = run.execution_id
    assert failing.clients['robot_1'].get_execution(execution_id)['state'] == 'UNKNOWN'


# 조회 API가 없는 클라이언트의 예외는 계속 미확정(보수적)
def test_submit_exception_without_lookup_is_uncertain():
    class NoLookup:
        def submit(self, **kwargs):
            raise ValueError('rejected')

    port = D1NavigationPort({'robot_1': NoLookup()}, CATALOG, enabled=True)
    world_spec = make_spec('task_x', 'box_x')
    state = gm.new_group_state(world_spec, MIXED, LIVE_KINDS)
    state.assignment = make_assignment('robot_1', 'robot_2')
    plan_step = gm.step_by_key(world_spec, 'src_nav_manipulator')
    execution, args = gm.build_execution(world_spec, state.assignment, plan_step, 0)
    intent = type('Intent', (), {'execution': execution, 'args': args, 'robot_id': 'robot_1',
                                 'step_key': 'src_nav_manipulator'})()
    with pytest.raises(PortError) as error:
        port.dispatch(intent)
    assert error.value.uncertain is True and error.value.reason == 'D1_SUBMIT_FAILED:ValueError'


# 7. A4 메시지 형식 거절 사유
@pytest.mark.parametrize('change, reason', [
    ({'robot_id': 'robot_2'}, 'ACTUATION_ROBOT_MISMATCH'),
    ({'schema_version': 1}, 'ACTUATION_SCHEMA_UNSUPPORTED'),
    ({'source_id': 'other'}, 'ACTUATION_SOURCE_UNEXPECTED'),
    ({'source_session_id': ''}, 'ACTUATION_SESSION_EMPTY'),
    ({'revision': 0}, 'ACTUATION_REVISION_UNSET'),
    ({'state': 9}, 'ACTUATION_STATE_UNKNOWN_VALUE'),
    ({'stamp_s': 0.0}, 'ACTUATION_STAMP_UNSET'),
    ({}, None),
])
def test_actuation_rejection(tmp_path, change, reason):
    world = World(tmp_path)
    fields = world.actuation('robot_1')
    for key, value in change.items():
        if key in fields:
            fields[key] = value
        else:
            fields['meta'][key] = value
    assert actuation_rejection(fields, 'robot_1') == reason


# ActuationState 메시지(속성) → 필드 사전
def test_actuation_fields_from_message():
    stamp = type('Stamp', (), {'sec': 12, 'nanosec': 500_000_000})()
    header = type('Header', (), {'stamp': stamp})()
    meta = type('Meta', (), {'header': header, 'schema_version': 2,
                             'source_id': 'a4_safety_gate', 'source_session_id': 's',
                             'revision': 7, 'valid': True})()
    msg = type('Msg', (), {'meta': meta, 'robot_id': 'robot_1', 'state': 4,
                           'drive_allowed': True, 'arm_allowed': False})()
    fields = actuation_fields(msg)
    assert fields['meta']['stamp_s'] == pytest.approx(12.5)
    assert (fields['state'], fields['drive_allowed'], fields['meta']['revision']) == (4, True, 7)
    assert actuation_rejection(fields, 'robot_1') is None


# 8. 정지 관측은 그 로봇이 배정된 진행 중 작업에만 간다. 형식 거절은 횟수만 센다
def test_actuation_routed_only_to_assigned_tasks(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    world.bridge.observe_actuation(world.actuation('robot_3'), world.clk.t, 'robot_3')
    assert ('ACTUATION', 'robot_3') not in world.state('task_a').observations

    world.bridge.observe_actuation(world.actuation('robot_1'), world.clk.t, 'robot_1')
    obs = world.state('task_a').observations[('ACTUATION', 'robot_1')]
    assert obs.provenance == LIVE and obs.value == gm.ACTUATION_STOPPED

    bad = world.actuation('robot_1', schema_version=1)
    assert world.bridge.observe_actuation(bad, world.clk.t, 'robot_1') == \
        'ACTUATION_SCHEMA_UNSUPPORTED'
    assert world.bridge.actuation_rejected['ACTUATION_SCHEMA_UNSUPPORTED'] == 1


# 9. 관측 전용 판정 축약: 효과·내용·근거 요약이 그대로인 관측은 원장 revision·사건을 바꾸지 않는다.
# 다음 기록 판정은 원장 revision과 맞아 충돌하지 않고, 재시작해도 원장을 그대로 읽는다
def test_observation_only_decisions_not_stored(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    world.stop_all()  # 첫 관측: 근거 요약(ACTUATION, LIVE)이 아직 없으면 게이트가 닫혀 누적 안 됨
    stored = {s.spec.task_id: s.revision for s in world.store.load_states()}
    events = len(world.store.events('task_a'))
    skipped = world.runtime.skipped_observation_writes

    for _ in range(20):
        world.wait(0.05)
        world.stop_all()

    assert world.runtime.skipped_observation_writes >= skipped + 40
    assert {s.spec.task_id: s.revision for s in world.store.load_states()} == stored
    assert len(world.store.events('task_a')) == events
    assert world.state('task_a').revision == stored['task_a']
    assert world.state('task_a').observations[('ACTUATION', 'robot_1')].revision == 21

    # 기록되는 판정(D1 수락)은 원장 revision과 맞는다
    world.clients['robot_1'].accept(world.clients['robot_1'].sent[0])
    world.bridge.poll()
    assert world.runtime.fault is None
    assert world.store.load_states()[0].revision == stored['task_a'] + 1

    restarted = world.restart()
    assert restarted.runtime.fault is None
    assert 'RESTORED_UNRECONCILED' in restarted.state('task_a').inhibit


# Tick도 같은 규칙: 아무것도 바꾸지 않는 Tick은 원장에 쓰지 않고, 시간초과를 낸 Tick은 기록한다
def test_tick_only_decisions_not_stored(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    revision = world.store.load_states()[0].revision
    events = len(world.store.events('task_a'))
    skipped = world.runtime.skipped_observation_writes

    for _ in range(30):
        world.wait(1.0)
        world.runtime.handle('task_a', Tick())

    assert world.runtime.skipped_observation_writes == skipped + 30
    assert world.store.load_states()[0].revision == revision
    assert len(world.store.events('task_a')) == events

    world.wait(world.runtime.registry.limits.navigation_result_timeout_s)
    world.runtime.handle('task_a', Tick())
    assert 'RESULT_TIMEOUT' in world.state('task_a').inhibit
    assert world.store.load_states()[0].revision == revision + 1
    assert world.store.events('task_a')[-1][0] == 'Tick'


# runtime에 준 주행 결과 대기(EngineLimits)가 엔진 판정에 쓰인다(live 노드 파라미터 전달 경로)
def test_runtime_uses_given_navigation_timeout(tmp_path):
    world = World(tmp_path, limits=EngineLimits(navigation_result_timeout_s=400.0))
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    assert world.runtime.registry.limits.navigation_result_timeout_s == 400.0
    assert world.runtime.registry.limits.result_timeout_s == EngineLimits().result_timeout_s

    world.wait(399.0)
    world.runtime.handle('task_a', Tick())
    assert 'RESULT_TIMEOUT' not in world.state('task_a').inhibit

    world.wait(1.5)
    world.runtime.handle('task_a', Tick())
    assert 'RESULT_TIMEOUT' in world.state('task_a').inhibit


# 관측이 단계 조건을 열면(효과 있음) 원장에 기록된다
def test_observation_opening_gate_is_stored(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    for robot in ('robot_1', 'robot_2'):
        client = world.clients[robot]
        client.accept(client.sent[0])
        client.finish(client.sent[0], 4)
    world.wait(0.05)
    world.bridge.poll()
    before = len(world.store.events('task_a'))

    world.wait(0.05)
    world.stop_all()
    state = world.state('task_a')
    assert state.steps['src_lock_manipulator'].status != 'PENDING'
    assert len(world.store.events('task_a')) > before
    assert ('ACTUATION', LIVE) in state.evidence_used


# 저장하지 않은 관측 판정의 사유는 작업·사유마다 처음 한 번 notes에 남기고 횟수를 센다
def test_skipped_observation_reasons_counted(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    source = MockObservationSource('mock_a4')
    for _ in range(3):
        world.wait(0.05)
        obs = source.make('ACTUATION', 'robot_1', gm.ACTUATION_STOPPED, world.clk())
        world.runtime.handle('task_a', ObservationReceived(obs))

    key = ('task_a', 'PROVENANCE_REJECTED')
    assert world.runtime.skipped_observation_reasons[key] == 3
    notes = [n for n in world.runtime.notes if n[0] == 'OBSERVATION_REASON_NOT_STORED']
    assert notes == [('OBSERVATION_REASON_NOT_STORED', 'task_a', 'PROVENANCE_REJECTED')]


# 10. 재시작: 진행 중 주행은 UNCERTAIN. D1 행이 비종료면 reconcile → 원장 재조회로 RECONCILED,
# 결과는 기록만(LATE_RESULT_RECORDED) 하고 RESTORED_UNRECONCILED·UNCERTAIN은 그대로다
def test_restart_reconcile_records_late_result_only(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    for robot in ('robot_1', 'robot_2'):
        world.clients[robot].accept(world.clients[robot].sent[0])
    world.bridge.poll()

    after = world.restart()
    state = after.state('task_a')
    assert state.steps['src_nav_manipulator'].status == 'UNCERTAIN'
    after.bridge.start_reconciliation()
    after.bridge.step_reconciliation()
    m_exec = after.clients['robot_1'].futures[0][0]
    assert [f[0] for f in after.clients['robot_2'].futures] != []

    ledger = after.clients['robot_1'].ledger
    after.clients['robot_1'].futures[0][1].complete(
        lambda: ledger.record_result(m_exec, 4, reconciled=True))
    after.bridge.step_reconciliation()
    after.bridge.poll()

    run = after.state('task_a').steps['src_nav_manipulator']
    assert run.status == 'UNCERTAIN' and run.outcome == gm.OUTCOME_SUCCEEDED
    assert 'RESTORED_UNRECONCILED' in after.state('task_a').inhibit
    codes = [p['code'] for k, p in after.store.events('task_a') if k == 'Note']
    assert 'RECONCILED' in codes
    reasons = [r for k, p in after.store.events('task_a') if k == 'StepResult'
               for r in p['reasons']]
    assert 'LATE_RESULT_RECORDED' in reasons
    # D1은 재대조 종료 확인에도 그 로봇을 보류한다(재시작 뒤 새 주행은 D 재시도 승인 필요)
    assert ledger.held('robot_1')['reason'] == 'NAV2_RECONCILED_ARRIVED'


# Nav2에 결과가 없어 원장이 그대로면 RECONCILE_INCONCLUSIVE → 간격 뒤 재시도 → 상한에서 GAVE_UP
def test_restart_reconcile_inconclusive_retries_then_gives_up(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    world.clients['robot_1'].accept(world.clients['robot_1'].sent[0])
    world.bridge.poll()

    after = world.restart()
    bridge = after.bridge
    bridge.start_reconciliation()
    client = after.clients['robot_1']
    for attempt in range(1, bridge.reconcile_max_attempts + 1):
        bridge.step_reconciliation()
        assert len(client.futures) == attempt
        client.futures[-1][1].complete()  # 응답은 왔지만 원장 변화 없음(D1 경고만)
        bridge.step_reconciliation()
        after.wait(bridge.reconcile_retry_s + 0.1)

    bridge.step_reconciliation()
    assert len(client.futures) == bridge.reconcile_max_attempts
    codes = [p['code'] for k, p in after.store.events('task_a') if k == 'Note']
    assert codes.count('RECONCILE_INCONCLUSIVE') == bridge.reconcile_max_attempts
    assert 'RECONCILE_GAVE_UP' in codes
    assert after.state('task_a').steps['src_nav_manipulator'].status == 'UNCERTAIN'


# 응답이 기한 안에 오지 않으면 RECONCILE_TIMEOUT 1회. 늦게 오면 그때 판정한다
def test_restart_reconcile_timeout_then_late_answer(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    world.clients['robot_1'].accept(world.clients['robot_1'].sent[0])
    world.bridge.poll()

    after = world.restart()
    bridge = after.bridge
    bridge.start_reconciliation()
    bridge.step_reconciliation()
    after.wait(bridge.reconcile_timeout_s + 0.1)
    bridge.step_reconciliation()
    bridge.step_reconciliation()
    timeouts = [p['detail']['robot_id'] for k, p in after.store.events('task_a')
                if k == 'Note' and p['code'] == 'RECONCILE_TIMEOUT']
    assert sorted(timeouts) == ['robot_1', 'robot_2']  # 로봇마다 1회(robot_2는 SENDING 상태)
    assert 'robot_1' in bridge.reconcile_pending

    client = after.clients['robot_1']
    execution_id, future = client.futures[0]
    future.complete(lambda: client.ledger.record_result(execution_id, 6, reconciled=True))
    bridge.step_reconciliation()
    notes = [p for k, p in after.store.events('task_a') if k == 'Note']
    assert notes[-1]['code'] == 'RECONCILED' and notes[-1]['detail']['late'] is True
    assert notes[-1]['detail']['state'] == 'ABORTED'
    assert 'robot_1' not in bridge.reconcile_pending and 'robot_2' in bridge.reconcile_pending


# 서비스 미준비(RuntimeError)는 노트 1회 후 간격을 두고 다시 시도, 행 없음·PREPARED는 노트만
def test_restart_reconcile_unavailable_absent_prepared(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    world.clients['robot_1'].accept(world.clients['robot_1'].sent[0])
    world.bridge.poll()
    m_exec = world.state('task_a').steps['src_nav_manipulator'].execution_id
    t_exec = world.state('task_a').steps['src_nav_transporter'].execution_id
    # robot_2 원장 행을 PREPARED로 되돌린 상황(예약 직후 중단)을 만든다
    world.clients['robot_2'].ledger.db.execute(
        "UPDATE executions SET state='PREPARED' WHERE execution_id=?", (t_exec,))

    after = world.restart()
    client = after.clients['robot_1']
    client.reconcile_error = RuntimeError('Nav2 GetResult service unavailable')
    bridge = after.bridge
    bridge.start_reconciliation()
    bridge.step_reconciliation()
    bridge.step_reconciliation()
    codes = [p['code'] for k, p in after.store.events('task_a') if k == 'Note']
    assert codes.count('RECONCILE_UNAVAILABLE') == 1
    assert 'D1_PREPARED_NOT_SENT_UNCONFIRMED' in codes
    assert client.futures == []

    client.reconcile_error = None
    after.wait(bridge.unavailable_retry_s + 0.1)
    bridge.step_reconciliation()
    assert [f[0] for f in client.futures] == [m_exec]

    # D1 원장에 행이 없으면 D1_EXECUTION_ABSENT
    other = World(tmp_path / 'absent')
    other.begin('task_b', 'box_b', 'robot_3', 'robot_4')
    restarted_clients = {r: FakeLiveD1(str(tmp_path / 'absent' / f'fresh_{r}.sqlite'), r)
                         for r in ROBOTS}
    other.store.close()
    fresh = World(tmp_path / 'absent', clients=restarted_clients)
    fresh.bridge.start_reconciliation()
    fresh.bridge.step_reconciliation()
    codes = [p['code'] for k, p in fresh.store.events('task_b') if k == 'Note']
    assert 'D1_EXECUTION_ABSENT' in codes


# 11. 정지 진단: stopped_after_arrival은 판정에 쓰지 않고 노트로만 남긴다
def test_stopped_after_arrival_is_diagnostic_only(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    for robot in ('robot_1', 'robot_2'):
        client = world.clients[robot]
        client.accept(client.sent[0])
        client.finish(client.sent[0], 4)
    world.bridge.poll()
    assert set(world.bridge.stop_diags) == {
        world.clients['robot_1'].sent[0], world.clients['robot_2'].sent[0]}

    # D1 진단 값이 거짓이어도 D2 게이트는 자체 정지 관측으로 열린다
    world.wait(0.05)
    world.stop_all()
    assert world.state('task_a').steps['src_lock_manipulator'].status != 'PENDING'
    world.bridge.poll()  # 다음 polling에서 뒤 단계가 열린 시점의 D1 값(거짓)을 기록

    world.wait(0.2)
    world.clients['robot_1'].stopped = True
    world.bridge.poll()
    notes = [p['detail'] for k, p in world.store.events('task_a')
             if k == 'Note' and p['code'] == 'STOPPED_AFTER_ARRIVAL_DIAG']
    robot_1 = [n for n in notes if n['robot_id'] == 'robot_1'][0]
    assert robot_1['value_when_next_step_opened'] is False
    assert robot_1['first_true_after_s'] == pytest.approx(0.25)

    world.wait(world.bridge.stop_diag_window_s + 1.0)
    world.bridge.poll()
    notes = [p['detail'] for k, p in world.store.events('task_a')
             if k == 'Note' and p['code'] == 'STOPPED_AFTER_ARRIVAL_DIAG']
    robot_2 = [n for n in notes if n['robot_id'] == 'robot_2'][0]
    assert robot_2['first_true_after_s'] is None


# 12. fixture 작업은 재시작 뒤 다시 admit·배정·시작하지 않는다(멱등). 입력이 다르면 거부
def test_admit_fixture_once_is_idempotent(tmp_path):
    world = World(tmp_path)
    spec = make_spec('task_a', 'box_a')
    assignment = {'task_a': make_assignment('robot_1', 'robot_2')}
    first = admit_fixture_once(world.runtime, [spec], assignment)
    assert first == {'admitted': ['task_a'], 'existing': []}
    sent = len(world.clients['robot_1'].sent)

    after = world.restart()
    again = admit_fixture_once(after.runtime, [spec], assignment)
    assert again == {'admitted': [], 'existing': ['task_a']}
    assert len(after.clients['robot_1'].sent) == 0 and sent == 1
    kinds = [k for k, _ in after.store.events('task_a')]
    assert kinds.count('AssignRoles') == 1 and kinds.count('StartTask') == 1

    with pytest.raises(gm.SpecError) as error:
        admit_fixture_once(after.runtime, [make_spec('task_a', 'box_other')], assignment)
    assert error.value.code == 'FIXTURE_TASK_MISMATCH'


# 13. 원장 노트는 작업 상태·revision을 바꾸지 않는다. 없는 작업 노트는 거부(횟수만 셈)
def test_note_does_not_change_task(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    revision = world.store.load_states()[0].revision
    world.bridge.note('task_a', 'TEST_NOTE', value=1)
    assert world.store.load_states()[0].revision == revision
    assert world.store.events('task_a')[-1] == ('Note', {'code': 'TEST_NOTE',
                                                         'detail': {'value': 1}})
    world.bridge.note('no_task', 'TEST_NOTE')
    assert world.bridge.note_failures == 1


# 14. 결과 수신 사건 순서와 D2 시험 대상 외 확인: 모의 상대는 live로 연 종류(정지)를 만들지 않는다
def test_counterpart_skips_live_kinds(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    world.mock.publish('task_a', ['stopped', 'stowed'])
    observations = world.state('task_a').observations
    assert ('ACTUATION', 'robot_1') not in observations
    assert observations[('LOAD', 'robot_2')].provenance == MOCK


# StepResult 직접 결합 확인(실행 ID 결합): D1 UUID와 다른 goal_uuid여도 execution_id로 붙는다
def test_result_binds_by_execution_id(tmp_path):
    world = World(tmp_path)
    world.begin('task_a', 'box_a', 'robot_1', 'robot_2')
    run = world.state('task_a').steps['src_nav_manipulator']
    world.runtime.handle('task_a', StepResult('', 'robot_1', gm.OUTCOME_SUCCEEDED, LIVE,
                                              execution_id=run.execution_id))
    assert world.state('task_a').steps['src_nav_manipulator'].status == 'SUCCEEDED'
