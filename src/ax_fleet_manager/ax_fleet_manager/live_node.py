"""D2 W6 개발 live 연결 노드(d2_dev_live): 혼합 개발 모드에서 D1 주행·A4 정지만 live로 연결한다.

- 모드는 DEVELOPMENT_MIXED, live_kinds는 정확히 ACTUATION·NAVIGATION이어야 한다(그 밖은 시작 거부, 종료 코드 2).
  조작·적재·배치·팔 후퇴·로컬 작업과 HOLD는 모의(MockCounterpart, provenance=MOCK)다.
- 같은 프로세스·같은 노드에 D1 NavigationClient를 robot_ids마다 하나씩 만든다(D1 원장은
  d1_store_dir/<robot>.sqlite). D1 SQLite가 생성 스레드 전용이라 SingleThreadedExecutor 하나로 돌린다.
- D2 원장(store_path) writer는 이 노드 하나다. 작업 목록 출력은 group_dev_publisher가 같은 원장을 읽기
  전용으로 읽어 /ax/dev/ 아래에 낸다. 이 노드는 Topic을 발행하지 않는다(진단은 로그·원장 노트만).
- 입력: /ax/<robot>/safety/actuation_state(A4, Schema 2). D1 클라이언트가 자체로 localization health·
  scan_filtered·actuation_state를 구독하고 /ax/<robot>/navigate_to_pose Action을 호출한다.
- 시작: 설정 파일 작업을 원장에 한 번만 넣고(재시작 시 재admit 없음) 배정한다. 시작(StartTask)은 배정 로봇의
  D1 입력·Nav2 서버가 준비된 뒤 한다. 재시작으로 복원된 미확정 주행은 재대조(reconcile)를 시작한다.
- 타이머(STEADY): 0.1 s polling(재대조 진행·D1 원장 polling·모의 상대 응답), Tick, 진단 로그.
- D1 준비 확인은 공개 API가 없어 NavigationClient의 비공개 _input_reason()과 Action client
  server_is_ready()를 읽기만 한다(D1에 공개 준비 API 요청 대상).
- 정차 자세·기한·주기는 개발 가정값이다. 실제 집기·적재·배치를 확인하지 않으므로 COMPLETED는 종단 완료가 아니다.
"""
import json
import sys
import time
from collections import Counter, deque
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from ax_interfaces.msg import ActuationState
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import (
    ConditionReachedException, ExternalShutdownException, ShutdownException,
    SingleThreadedExecutor, TimeoutException,
)
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from . import group_model as gm
from .dev_counterpart import MockCounterpart
from .group_machine import EngineLimits
from .group_events import StartTask, Tick
from .live_adapters import D1NavigationPort, actuation_fields
from .live_bridge import LiveBridge, admit_fixture_once, parse_live_config
from .node_config import ConfigError, node_mode, shutdown_in_progress
from .ports import MockLocalTaskPort
from .runtime import GroupRuntime
from .task_store import StoreError, TaskStore

REQUIRED_LIVE_KINDS = (gm.LIVE_KIND_ACTUATION, gm.LIVE_KIND_NAVIGATION)
SUPPORTED_ROBOTS = ('robot_1', 'robot_2', 'robot_3', 'robot_4')
MAX_LIVE_FILE_BYTES = 256 * 1024
# A4 actuation_state 발행 QoS와 같게(reliable·transient_local·keep_last 1, safety_gate.cpp)
STATE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
# polling 1회에 응답하는 모의 요청 수. 판정 1건 원장 쓰기가 수 ms(fsync)라 연쇄 응답을 한 콜백에 몰면
# 0.1~0.24 s 콜백이 생겨 같은 실행기의 D1 입력 감시(scan 0.5 s)가 밀렸다(S2 측정)
MOCK_RESPONSES_PER_POLL = 1
# 모의 근거 재발행 최소 간격(s, 2 Hz 이하). 근거 대기 작업에만 낸다(S2 검토 (가))
MOCK_REFRESH_PERIOD_S = 0.5
# 콜백 시간 표본 상한(종류별)
MAX_SAMPLES = 20000


class CallbackStats:
    """콜백 처리 시간·타이머 간격 표본(종류별, 초). 최대·p95 요약을 만든다."""

    # 종류별 표본 버퍼
    def __init__(self):
        self.samples = {}

    # 표본 하나 기록
    def record(self, label, seconds):
        self.samples.setdefault(label, deque(maxlen=MAX_SAMPLES)).append(seconds)

    # 종류별 {count, max_ms, p95_ms} 요약
    def summary(self):
        out = {}
        for label, values in sorted(self.samples.items()):
            ordered = sorted(values)
            p95 = ordered[min(len(ordered) - 1, int(0.95 * (len(ordered) - 1) + 0.5))]
            out[label] = {'count': len(ordered), 'max_ms': round(ordered[-1] * 1e3, 3),
                          'p95_ms': round(p95 * 1e3, 3)}

        return out


class TimedExecutor(SingleThreadedExecutor):
    """SingleThreadedExecutor와 같되, 실행한 콜백 하나의 처리 시간을 실체 종류별로 기록한다.

    rclpy Jazzy SingleThreadedExecutor._spin_once_impl과 같은 순서로 처리한다(개발 측정용).
    """

    # 측정 기록처와 실체 이름 함수를 받는다
    def __init__(self, stats, label_of):
        super().__init__()
        self.stats = stats
        self.label_of = label_of
        # 실체별 직전 실행 시작 시각(구독 수신 간격 측정용)
        self.last_start = {}

    # 준비된 콜백 하나 실행 + 처리 시간 기록
    def _spin_once_impl(self, timeout_sec=None, wait_condition=lambda: False):
        try:
            handler, entity, _ = self.wait_for_ready_callbacks(timeout_sec, None, wait_condition)
        except (ShutdownException, TimeoutException, ConditionReachedException):
            return

        started = time.perf_counter()
        label = self.label_of(entity)
        if label.startswith('sub:'):
            previous = self.last_start.get(id(entity))
            if previous is not None:
                self.stats.record('interval:' + label, started - previous)
            self.last_start[id(entity)] = started
        handler()
        self.stats.record('executor:' + label, time.perf_counter() - started)
        if handler.exception() is not None:
            raise handler.exception()
        handler.result()


# D1 NavigationClient 클래스(설치 모듈 ax_navigation). 없으면 시작 거부
def navigation_client_class():
    try:
        from ax_navigation.navigation_client import NavigationClient
    except ImportError as error:
        raise ConfigError(f'ax_navigation 설치 모듈을 찾지 못함: {error}') from error

    return NavigationClient


# live 설정 파일 읽기(크기 상한)
def load_live_file(path, robot_ids):
    data_path = Path(path)
    if data_path.stat().st_size > MAX_LIVE_FILE_BYTES:
        raise ConfigError(f'설정 크기 상한 초과: {MAX_LIVE_FILE_BYTES} bytes')

    try:
        data = json.loads(data_path.read_text(encoding='utf-8'))
    except (OSError, ValueError) as error:
        raise ConfigError(f'설정 읽기 실패: {error}') from error

    return parse_live_config(data, robot_ids)


# 노드 파라미터 검사: 혼합 모드·live 종류·로봇 목록·원장 경로·주기. 검사한 값 사전을 돌려준다
def check_live_parameters(mode, live_kinds, robot_ids, store_path, d1_store_dir, periods):
    live_kinds = node_mode(mode, live_kinds)
    if mode != gm.MODE_DEVELOPMENT_MIXED or set(live_kinds) != set(REQUIRED_LIVE_KINDS):
        raise ConfigError('LIVE_NODE_REQUIRES_MIXED_ACTUATION_NAVIGATION: '
                          f'{mode} {list(live_kinds)}')

    robots = tuple(robot_ids)
    if not robots or len(set(robots)) != len(robots) or not set(robots) <= set(SUPPORTED_ROBOTS):
        raise ConfigError(f'robot_ids는 {SUPPORTED_ROBOTS} 중 중복 없는 목록: {list(robots)}')

    if not store_path or not d1_store_dir:
        raise ConfigError('store_path와 d1_store_dir가 필요하다')

    d1_dir = Path(d1_store_dir).resolve()
    d1_files = {d1_dir / f'{robot}.sqlite' for robot in robots}
    if Path(store_path).resolve() in d1_files:
        raise ConfigError('D2 원장과 D1 원장은 다른 파일이어야 한다')

    for name, (value, low, high) in periods.items():
        if not low <= value <= high:
            raise ConfigError(f'{name}는 {low}~{high}')

    return live_kinds, robots, d1_dir


class LiveDevNode(Node):
    """D2 개발 live 연결 노드. client_class는 시험에서 D1 클라이언트를 바꿀 때만 준다."""

    # 매개변수 검사 → 원장·D1 클라이언트·포트·결합 준비 → 구독·타이머 → 설정 작업 수용·재대조 시작
    def __init__(self, stats=None, client_class=None):
        super().__init__('d2_dev_live')
        self.stats = stats or CallbackStats()
        self.labels = {}
        declare = self.declare_parameter
        mode = declare('mode', gm.MODE_DEVELOPMENT_MIXED).value
        live_kinds = declare('live_kinds', list(REQUIRED_LIVE_KINDS),
                             ParameterDescriptor(dynamic_typing=True)).value
        robot_ids = declare('robot_ids', list(SUPPORTED_ROBOTS)).value
        store_path = declare('store_path', '').value
        d1_store_dir = declare('d1_store_dir', '').value
        default_file = str(Path(get_package_share_directory('ax_fleet_manager'))
                           / 'config' / 'dev_live.json')
        live_file = declare('live_file', default_file).value
        map_revision = declare('map_revision', 2).value
        poll = declare('poll_period_s', 0.1).value
        tick = declare('tick_period_s', 1.0).value
        diag = declare('diag_period_s', 10.0).value
        start_timeout = declare('start_timeout_s', 60.0).value
        reconcile_timeout = declare('reconcile_timeout_s', 10.0).value
        # 주행 결과 대기 시간초과(s, 개발 가정값). 기본은 엔진 기본값 그대로
        nav_timeout = declare('navigation_result_timeout_s',
                              EngineLimits().navigation_result_timeout_s).value
        self.stats_file = declare('stats_file', '').value

        live_kinds, robots, d1_dir = check_live_parameters(
            mode, live_kinds, robot_ids, store_path, d1_store_dir,
            {'poll_period_s': (poll, 0.02, 1.0), 'tick_period_s': (tick, 0.1, 10.0),
             'diag_period_s': (diag, 1.0, 600.0), 'start_timeout_s': (start_timeout, 1.0, 600.0),
             'reconcile_timeout_s': (reconcile_timeout, 0.5, 600.0),
             'navigation_result_timeout_s': (nav_timeout, 30.0, 1200.0)})
        fixture_id, catalog, specs, assignments = load_live_file(live_file, robots)
        if catalog.map_revision != map_revision:
            raise ConfigError(f'MAP_REVISION_MISMATCH: 카탈로그 {catalog.map_revision} != '
                              f'노드 {map_revision}')

        client_class = client_class or navigation_client_class()
        d1_dir.mkdir(parents=True, exist_ok=True)
        self.store = TaskStore(store_path)
        self.d1_clients = {}
        try:
            for robot in robots:
                self.d1_clients[robot] = client_class(self, robot, str(d1_dir / f'{robot}.sqlite'))
        except Exception:
            self.close()
            raise

        self.local = MockLocalTaskPort('live')
        ports = {'NAVIGATION': D1NavigationPort(self.d1_clients, catalog, enabled=True),
                 'LOCAL_TASK': self.local}
        self.runtime = GroupRuntime(self.store, ports, self._engine_clock,
                                    map_revision=catalog.map_revision,
                                    locations=catalog.revisions(), mode=mode,
                                    live_kinds=live_kinds,
                                    limits=EngineLimits(
                                        navigation_result_timeout_s=float(nav_timeout)))
        self.mock = MockCounterpart(self.runtime, self.local, None, self._engine_clock,
                                    live_kinds=live_kinds)
        self._count_store_writes()
        self.bridge = LiveBridge(self.runtime, self.d1_clients, note_log=self.get_logger().info,
                                 reconcile_timeout_s=reconcile_timeout)

        for robot in robots:
            self.create_subscription(
                ActuationState, f'/ax/{robot}/safety/actuation_state',
                lambda msg, robot=robot: self._on_actuation(robot, msg), STATE_QOS)

        admitted = admit_fixture_once(self.runtime, specs, assignments, start=False)
        self.pending_start = list(admitted['admitted'])
        self.start_deadline = time.monotonic() + start_timeout
        self.start_timed_out = False
        self.bridge.start_reconciliation()

        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_poll = None
        self.last_refresh = float('-inf')
        self.refreshed_tasks = 0
        # refresh 1회당 원장 트랜잭션 수 분포
        self.refresh_tx_histogram = Counter()
        self.poll_period = poll
        self._timer('poll', poll, self._on_poll, steady)
        self._timer('tick', tick, self._on_tick, steady)
        self._timer('diag', diag, self._on_diag, steady)

        self.get_logger().info(
            f'D2 개발 live 노드 시작: fixture={fixture_id} robots={list(robots)} '
            f'admitted={admitted["admitted"]} existing={admitted["existing"]} '
            f'reconcile_queue={self._queue_sizes()} navigation_result_timeout_s={nav_timeout} '
            '(DEVELOPMENT_MIXED: 주행·정지만 live, '
            '조작·적재·배치는 모의. Topic 발행 없음)')

    # 이름 붙은 STEADY 타이머(측정 이름 기록)
    def _timer(self, label, period, callback, clock):
        timer = self.create_timer(period, callback, clock=clock)
        self.labels[id(timer)] = 'timer:' + label

        return timer

    # 실행기 실체 → 측정 이름(구독은 Topic, 이 노드 타이머는 이름, 그 밖은 종류)
    def label_of(self, entity):
        if id(entity) in self.labels:
            return self.labels[id(entity)]

        topic = getattr(entity, 'topic_name', None)
        if topic:
            kind = topic.rsplit('/', 1)[-1]
            return 'sub:' + ('scan' if kind == 'scan_filtered' else kind)

        return type(entity).__name__ if entity is not None else 'other'

    # 엔진 시계: CLOCK_BOOTTIME과 ROS 시각(sim이면 sim). ROS 시각 0이면 시각 무효
    def _engine_clock(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        return gm.ClockSnapshot(time.clock_gettime(time.CLOCK_BOOTTIME), now, now > 0.0)

    # A4 정지 상태 수신 → 형식 검사·전달(수신 시각은 CLOCK_BOOTTIME)
    def _on_actuation(self, robot, msg):
        started = time.perf_counter()
        received = time.clock_gettime(time.CLOCK_BOOTTIME)
        self.bridge.observe_actuation(actuation_fields(msg), received, robot)
        self.stats.record('cb:actuation', time.perf_counter() - started)

    # 주기 처리: 시작 대기 작업 시작 → 재대조 진행 → D1 원장 polling → 모의 상대 응답·근거 재발행
    def _on_poll(self):
        started = time.perf_counter()
        if self.last_poll is not None:
            self.stats.record('interval:poll', started - self.last_poll)
        self.last_poll = started

        self._start_ready_tasks()
        mark = time.perf_counter()
        self.bridge.step_reconciliation()
        self.stats.record('cb:reconcile', time.perf_counter() - mark)
        mark = time.perf_counter()
        self.bridge.poll()
        self.stats.record('cb:poll_d1', time.perf_counter() - mark)
        mark = time.perf_counter()
        self.write_phase = 'respond'
        self.mock.respond(limit=MOCK_RESPONSES_PER_POLL)
        self.stats.record('cb:mock_respond', time.perf_counter() - mark)
        if started - self.last_refresh >= MOCK_REFRESH_PERIOD_S:
            self.last_refresh = started
            refresh_mark = time.perf_counter()
            before = self.store_transactions['refresh']
            self.write_phase = 'refresh'
            self.refreshed_tasks += self.mock.refresh()
            self.stats.record('cb:mock_refresh', time.perf_counter() - refresh_mark)
            self.refresh_tx_histogram[self.store_transactions['refresh'] - before] += 1
        self.write_phase = 'other'
        self.stats.record('cb:mock', time.perf_counter() - mark)
        self.stats.record('cb:poll_total', time.perf_counter() - started)

    # D1 클라이언트 준비(입력 감시 통과 + Nav2 Action 서버 준비). 공개 API가 없어 비공개 값을 읽기만 한다
    def _d1_ready(self, robot):
        client = self.d1_clients[robot]
        try:
            return not client._input_reason() and client.client.server_is_ready()
        except Exception:  # noqa: BLE001 - 준비 확인 실패는 미준비로 본다
            return False

    # 이번 실행에서 수용한 작업 중 배정 로봇 D1이 모두 준비된 작업을 시작한다. 기한을 넘기면 로그 1회
    def _start_ready_tasks(self):
        if not self.pending_start:
            return

        for task_id in list(self.pending_start):
            state = self.runtime.registry.states[task_id]
            if state.assignment is None:
                self.pending_start.remove(task_id)
                continue
            if all(self._d1_ready(robot) for robot in state.assignment.robots()):
                self.runtime.handle(task_id, StartTask())
                self.pending_start.remove(task_id)
                self.get_logger().info(f'작업 시작: {task_id} {state.assignment.robots()}')

        expired = time.monotonic() > self.start_deadline
        if self.pending_start and not self.start_timed_out and expired:
            self.start_timed_out = True
            reasons = {robot: self._ready_reason(robot) for robot in self.d1_clients}
            self.get_logger().error(f'D1 준비 기한 초과, 시작 보류: {self.pending_start} {reasons}')

    # 로봇 D1 미준비 사유(로그용)
    def _ready_reason(self, robot):
        client = self.d1_clients[robot]
        try:
            reason = client._input_reason()
            server = client.client.server_is_ready()
        except Exception as error:  # noqa: BLE001
            return f'CHECK_FAILED:{type(error).__name__}'

        return reason or ('' if server else 'NAV2_SERVER_NOT_READY')

    # 진행 중 작업마다 Tick(시간초과 판정). 아무것도 바꾸지 않는 Tick은 원장에 쓰지 않는다
    def _on_tick(self):
        started = time.perf_counter()
        for task_id, state in list(self.runtime.registry.states.items()):
            if state.task_state not in gm.TERMINAL_TASK_STATES:
                self.runtime.handle(task_id, Tick())
        self.stats.record('cb:tick', time.perf_counter() - started)

    # 원장 판정 기록 횟수·시간을 처리 단계(respond·refresh·other)와 사건 종류별로 센다(진단, 동작 불변)
    def _count_store_writes(self):
        self.write_phase = 'other'
        self.store_writes = Counter()
        record = self.store.record_decision

        # 원래 기록 함수를 그대로 부르고 횟수·시간만 남긴다
        def counted(task_id, expected_revision, decision, event_kind, payload):
            mark = time.perf_counter()
            try:
                return record(task_id, expected_revision, decision, event_kind, payload)
            finally:
                self.store_writes[f'{self.write_phase}:{event_kind}'] += 1
                self.stats.record('store:record_decision', time.perf_counter() - mark)

        self.store.record_decision = counted
        self.store_transactions = Counter()
        open_tx = self.store._tx

        # 모든 원장 쓰기 트랜잭션(판정·실행 기록 표·노트)을 처리 단계별로 센다
        def counted_tx():
            self.store_transactions[self.write_phase] += 1
            return open_tx()

        self.store._tx = counted_tx

    # 로봇별 재대조 대기열 크기
    def _queue_sizes(self):
        return {robot: len(queue) for robot, queue in self.bridge.reconcile_queue.items() if queue}

    # 진단 사전(로그·통계 파일 공용)
    def diagnostics(self):
        runtime, bridge = self.runtime, self.bridge
        reasons = Counter()
        for (_, reason), count in runtime.skipped_observation_reasons.items():
            reasons[reason] += count

        return {
            'skipped_writes': runtime.skipped_observation_writes,
            'store_writes': dict(self.store_writes),
            'refreshed_tasks': self.refreshed_tasks,
            'store_transactions': dict(self.store_transactions),
            'refresh_tx_histogram': {str(k): v for k, v in sorted(
                self.refresh_tx_histogram.items())},
            'skipped_reasons': dict(reasons),
            'actuation_rejected': dict(bridge.actuation_rejected),
            'note_failures': bridge.note_failures,
            'reconcile_queue': self._queue_sizes(),
            'reconcile_pending': sorted(bridge.reconcile_pending),
            'reconcile_blocked': sorted(robot for robot, p in bridge.reconcile_pending.items()
                                        if p['timed_out']),
            'runtime_fault': runtime.fault,
            'd1_holds': self._d1_holds(),
            'pending_start': list(self.pending_start),
            'tasks': {task_id: [state.task_state, list(state.inhibit)]
                      for task_id, state in runtime.registry.states.items()},
            'timing': self.stats.summary(),
        }

    # 로봇별 D1 보류 사유(D1 원장 held 조회, 읽기만). 조회 실패는 사유 문자열
    def _d1_holds(self):
        holds = {}
        for robot, client in self.d1_clients.items():
            try:
                hold = client.ledger.held(robot)
            except Exception as error:  # noqa: BLE001 - 진단 값일 뿐이다
                hold = {'reason': f'READ_FAILED:{type(error).__name__}'}
            if hold:
                holds[robot] = hold['reason']

        return holds

    # 주기 진단 로그(+ 통계 파일)
    def _on_diag(self):
        info = self.diagnostics()
        text = json.dumps(info, ensure_ascii=False, sort_keys=True)
        self.get_logger().info('D2 live 진단: ' + text)
        self.write_stats(info)

    # 통계 파일 쓰기(설정했을 때만, 임시 파일 뒤 교체)
    def write_stats(self, info=None):
        if not self.stats_file:
            return

        path = Path(self.stats_file)
        temp = path.with_suffix(path.suffix + '.tmp')
        temp.write_text(json.dumps(info or self.diagnostics(), ensure_ascii=False, sort_keys=True,
                                   default=str), encoding='utf-8')
        temp.replace(path)

    # D1 클라이언트·원장 닫기
    def close(self):
        for client in getattr(self, 'd1_clients', {}).values():
            try:
                client.close()
            except Exception as error:  # noqa: BLE001 - 종료 중 정리 실패는 기록만
                self.get_logger().warning(f'D1 클라이언트 닫기 실패: {error}')
        if getattr(self, 'store', None) is not None:
            self.store.close()


# 진입점. 설정 거부는 종료 코드 2. 실행기는 콜백 처리 시간을 재는 SingleThreadedExecutor
def main(args=None):
    rclpy.init(args=args)
    node = None
    code = 0
    stats = CallbackStats()

    try:
        node = LiveDevNode(stats)
        executor = TimedExecutor(stats, node.label_of)
        executor.add_node(node)
        executor.spin()
    except (ConfigError, gm.SpecError, StoreError, ValueError, OSError) as error:
        print(f'[d2_dev_live] 시작 거부: {error}', file=sys.stderr)
        code = 2
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        # 종료 신호 처리 중 spin에서 올라온 RuntimeError만 정상 종료로 본다. 그 밖에는 그대로 올린다
        if not shutdown_in_progress(rclpy.ok):
            raise
        get_logger('d2_dev_live').info(f'종료 신호 처리 중 spin RuntimeError를 정상 종료로 처리: {error}')
    finally:
        if node is not None:
            try:
                node.write_stats()
            except OSError:
                pass
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return code


if __name__ == '__main__':
    sys.exit(main())
