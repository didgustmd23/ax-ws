"""d2_dev_live(D2 개발 live 연결 노드)의 실제 DDS 시험(격리 설치본, 가짜 Nav2·A4·위치·scan, Gazebo 없음).

확인:
- 설정 거부(모의 모드·live 종류·지도 revision·로봇 목록·주행 결과 대기 30~1200 s 밖) 종료 코드 2
- robot_1~4·2작업 COMPLETED, evidence_used(주행·정지만 LIVE), 로봇별 goal 2개, group_dev_publisher 읽기
  전용 출력(/ax/dev/, d2_dev_mixed), 노드 발행 Topic 없음, /ax/fleet·cmd_vel 발행자 0, SIGINT 종료 0
- 주행 중단(robot_3 abort)·지연(robot_1 4 s): 한 작업 완료, 다른 작업 STEP_FAILED
- 재시작(Nav2 goal 진행 중, GetResult 무응답): UNCERTAIN·RESTORED_UNRECONCILED 유지, fixture 재admit 없음,
  재전송 없음, RECONCILE_TIMEOUT 뒤 늦은 응답으로 RECONCILED(ARRIVED)
- 재시작(Nav2도 재시작해 goal 없음): RECONCILE_INCONCLUSIVE 3회 → RECONCILE_GAVE_UP
- 콜백 처리 시간·수신 간격(최대·p95): 통계 파일을 AX_D2_LIVE_STATS_DIR(기본 임시 폴더)에 남긴다
시각: 가짜 프로세스가 time.monotonic 기반 /clock을 내고 노드는 use_sim_time으로 돈다(WSL 시스템 시계 역행 배제).
환경: 검증할 격리 install(ax_navigation·ax_fleet_manager)을 source한 셸. domain은 80~89에서 빈 곳을 예약한다.
"""
import json
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import sys
import tempfile
from threading import Lock
import time
from types import SimpleNamespace
import unittest

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from ax_interfaces.msg import GroupTaskList, LoadState, ToolHoldState
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ros_test_domain  # noqa: E402

RUN_TAG = f'd2_live_ros_{os.getpid()}'
FAKES = str(Path(__file__).resolve().parent / 'd2_live_fakes.py')
ROBOTS = ('robot_1', 'robot_2', 'robot_3', 'robot_4')
OUTPUT_TOPIC = '/ax/dev/d2_live/fleet_tasks'
STATE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
TASK_COMPLETED = 4
OUTPUT_TAIL_LINES = 40
_domain_state = None


def test_real_cargo_observation_is_bound_to_the_assigned_transporter_and_object():
    from ax_fleet_manager.live_node import LiveDevNode

    seen = []
    states = [
        SimpleNamespace(spec=SimpleNamespace(task_id='test-1', object_id='box'),
                        assignment=SimpleNamespace(transporter_robot_id='robot_2')),
        SimpleNamespace(spec=SimpleNamespace(task_id='test-2', object_id='other'),
                        assignment=SimpleNamespace(transporter_robot_id='robot_4')),
    ]
    runtime = SimpleNamespace(states=lambda: states,
                              handle=lambda task, event: seen.append((task, event.observation)))
    message = LoadState(robot_id='robot_2', object_id='box', state=LoadState.STOWED,
                        source=LoadState.SOURCE_COMBINED, contact=True, in_zone=True)
    meta = message.meta
    meta.schema_version, meta.revision = 1, 10
    meta.source_id, meta.source_session_id = 'a3_sim_cargo_load', 'cargo-test-session'
    meta.valid, meta.header.stamp.sec = True, 20
    node = SimpleNamespace(runtime=runtime)
    LiveDevNode._on_load(node, 'robot_2', message)
    assert len(seen) == 1 and seen[0][0] == 'test-1'
    assert seen[0][1].valid and seen[0][1].provenance == 'LIVE'

    message.object_id = 'other'
    LiveDevNode._on_load(node, 'robot_2', message)
    assert not seen[-1][1].valid

    meta.source_id = 'a3_mock'
    LiveDevNode._on_load(node, 'robot_2', message)
    assert len(seen) == 2


def test_real_hold_observation_excludes_mock_proof_and_other_robots():
    from ax_fleet_manager.live_node import LiveDevNode

    seen = []
    state = SimpleNamespace(spec=SimpleNamespace(task_id='test-1'),
                            assignment=SimpleNamespace(manipulator_robot_id='robot_1'))
    runtime = SimpleNamespace(states=lambda: [state],
                              handle=lambda task, event: seen.append((task, event.observation)))
    node = SimpleNamespace(runtime=runtime)
    message = ToolHoldState(robot_id='robot_1', object_id='box', state=ToolHoldState.RELEASED,
                            evidence='ATTACH_STATE')
    meta = message.meta
    meta.source_id, meta.source_session_id = 'c4_manipulate_object_server', 'c4-test'
    meta.schema_version, meta.revision, meta.valid = 1, 3, True
    meta.header.stamp.sec = 20
    LiveDevNode._on_hold(node, 'robot_3', message)
    assert not seen
    LiveDevNode._on_hold(node, 'robot_1', message)
    assert len(seen) == 1 and seen[0][0] == 'test-1'
    assert seen[0][1].valid and seen[0][1].provenance == 'LIVE'
    message.evidence = 'MOCK_ATTACH_STATE'
    LiveDevNode._on_hold(node, 'robot_1', message)
    assert len(seen) == 1


def test_placement_requires_fresh_stationary_pose_inside_registered_bounds():
    from ax_fleet_manager.group_model import ClockSnapshot
    from ax_fleet_manager.sim_placement import SimPlacement

    observer = SimPlacement.__new__(SimPlacement)
    observer.lock, observer.session = Lock(), 'placement-test'
    observer.windows, observer.last_ros = {}, 0.
    observer.locations = {'drop': [[0., 1.], [0., 1.], [0., 1.]]}
    spec = SimpleNamespace(task_id='task', task_revision=1, destination_location_id='drop',
                           object_id='box')
    assignment = SimpleNamespace(assignment_generation=1, manipulator_robot_id='robot_1')
    state = SimpleNamespace(spec=spec, assignment=assignment, task_state='RUNNING')
    seen = []
    runtime = SimpleNamespace(states=lambda: [state],
                              handle=lambda _, event: seen.append(event.observation))
    for step in range(4):
        sim = 1. + step * 0.2
        observer.sample = (sim, time.monotonic(), {'box': (0.5, 0.5, 0.5)})
        observer.publish(runtime, ClockSnapshot(10., sim))
    assert [obs.valid for obs in seen] == [False, False, False, True]
    observer.sample = (1.8, time.monotonic(), {'box': (1.1, 0.5, 0.5)})
    observer.publish(runtime, ClockSnapshot(10.2, 1.8))
    assert not seen[-1].valid


def test_live_arm_evidence_uses_joint_window_and_expires():
    from ax_fleet_manager.group_model import ClockSnapshot
    from ax_fleet_manager.live_node import LiveDevNode
    from ax_task_executor.arm_retraction import ArmRetractionObserver
    from sensor_msgs.msg import JointState

    robot = 'robot_1'
    proof = ArmRetractionObserver(['joint'], [0.5], True)
    seen = []
    task = SimpleNamespace(task_state='RUNNING', spec=SimpleNamespace(task_id='task'),
                           assignment=SimpleNamespace(manipulator_robot_id=robot))
    runtime = SimpleNamespace(states=lambda: [task],
                              handle=lambda _, event: seen.append(event.observation))
    now = [1.]
    node = SimpleNamespace(runtime=runtime, arm_proofs={robot: proof},
                           arm_status={}, arm_sessions={robot: 'arm-profile-test'},
                           _engine_clock=lambda: ClockSnapshot(time.monotonic(), now[0]))
    joint = JointState(name=['joint'], position=[0.5], velocity=[0.0])
    for index in range(4):
        now[0] = 1. + index * 0.2
        joint.header.stamp.sec = 1
        joint.header.stamp.nanosec = index * 200_000_000
        proof.update(joint, now[0], time.monotonic())
        LiveDevNode._publish_arm_observations(node)
    assert seen[-1].valid and seen[-1].value == 1
    assert not seen[0].valid
    now[0] = 2.
    LiveDevNode._publish_arm_observations(node)
    assert not seen[-1].valid


# 모듈 domain 예약과 빈 domain 확인
def setUpModule():
    global _domain_state
    _domain_state = ros_test_domain.enter_module_domain(range(80, 90))
    found = ros_test_domain.conflicting_nodes(
        _domain_state['domain'], r'^(?!/ax_test_domain_probe$).+', wait_s=3.0)
    if found:
        ros_test_domain.leave_module_domain(_domain_state)
        raise AssertionError(ros_test_domain.conflict_message(_domain_state['domain'], found))
    os.environ['AX_RUN_TAG'] = RUN_TAG


# domain 반환
def tearDownModule():
    ros_test_domain.leave_module_domain(_domain_state)


# 가짜 Nav2 행동 설정(기본 0.5 s 뒤 성공)
def behaviors(**overrides):
    data = {robot: {'mode': 'succeed', 'delay_s': 0.5} for robot in ROBOTS}
    data.update(overrides)
    return data


# D2 원장 작업 상태(복원 규칙 적용 없이 그대로, 읽기 전용)
def read_tasks(path):
    db = sqlite3.connect(f'file:{path}?mode=ro', uri=True, timeout=5.0)
    try:
        return {task_id: json.loads(text) for task_id, text in db.execute(
            'SELECT task_id, state_json FROM tasks')}
    finally:
        db.close()


# D2 원장 사건(kind, payload)
def read_events(path, task_id):
    db = sqlite3.connect(f'file:{path}?mode=ro', uri=True, timeout=5.0)
    try:
        return [(kind, json.loads(text)) for kind, text in db.execute(
            'SELECT kind, payload_json FROM events WHERE task_id=? ORDER BY id', (task_id,))]
    finally:
        db.close()


# D1 로봇 원장 실행 상태 목록
def read_d1(path):
    if not Path(path).exists():
        return []
    db = sqlite3.connect(f'file:{path}?mode=ro', uri=True, timeout=5.0)
    try:
        return [state for (state,) in db.execute('SELECT state FROM executions ORDER BY rowid')]
    except sqlite3.OperationalError:
        return []
    finally:
        db.close()


class D2LiveNodeRosTest(unittest.TestCase):
    """설치된 d2_dev_live를 가짜 상대와 함께 하위 프로세스로 띄워 확인한다."""

    # 실행 파일·임시 폴더·rclpy 시험 노드 준비
    @classmethod
    def setUpClass(cls):
        prefix = Path(get_package_prefix('ax_fleet_manager')) / 'lib' / 'ax_fleet_manager'
        cls.live_exe = str(prefix / 'd2_dev_live')
        cls.publisher_exe = str(prefix / 'group_dev_publisher')
        cls.live_file = Path(get_package_share_directory('ax_fleet_manager')) / 'config' \
            / 'dev_live.json'
        cls.tmp = Path(tempfile.mkdtemp(prefix='ax_d2_live_ros_'))
        cls.stats_dir = Path(os.environ.get('AX_D2_LIVE_STATS_DIR', str(cls.tmp / 'stats')))
        cls.stats_dir.mkdir(parents=True, exist_ok=True)
        rclpy.init()
        cls.node = rclpy.create_node('d2_live_ros_probe')

    # 정리(임시 폴더는 지우지 않고 경로를 남긴다), 남은 하위 프로세스 0 확인
    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        print(f'[d2_live_ros] 임시 폴더: {cls.tmp}', file=sys.stderr)
        left = ros_test_domain.processes_with(f'AX_RUN_TAG={RUN_TAG}')
        assert [pid for pid in left if pid != os.getpid()] == [], left

    # 시험별 폴더·하위 프로세스 목록
    def setUp(self):
        self.procs = []
        self.dir = self.tmp / self._testMethodName
        self.dir.mkdir()
        self.store = self.dir / 'd2.sqlite'
        self.d1_dir = self.dir / 'd1'

    # 남은 하위 프로세스 정리
    def tearDown(self):
        for proc in reversed(self.procs):
            self.stop(proc)

    # 하위 프로세스 SIGINT 정지, 종료 코드(정지한 프로세스는 이후 대기 중 생존 확인에서 뺀다)
    def stop(self, proc):
        proc.stopped = True
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                return proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        return proc.returncode

    # 하위 프로세스 실행(출력은 파일)
    def spawn(self, args, name):
        log_path = self.dir / f'{name}_{len(self.procs):02d}.log'
        env = dict(os.environ, RCUTILS_LOGGING_BUFFERED_STREAM='0', PYTHONUNBUFFERED='1')
        with open(log_path, 'w') as log:
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, text=True, env=env)
        proc.log_path = log_path
        proc.stopped = False
        self.procs.append(proc)
        return proc

    # 가짜 상대 실행
    def start_fakes(self, robot_behaviors, name='fakes'):
        config = {'robots': robot_behaviors, 'status_file': str(self.dir / f'{name}.json'),
                  'scan_hz': 10.0, 'scan_points': 360}
        proc = self.spawn([sys.executable, FAKES, json.dumps(config)], name)
        proc.status_file = Path(config['status_file'])
        deadline = time.monotonic() + 15.0
        while not proc.status_file.exists():
            self.assertIsNone(proc.poll(), self.tails())
            self.assertLess(time.monotonic(), deadline, self.tails())
            time.sleep(0.1)
        return proc

    # 가짜 상대 상태(로봇별 goal·취소 수)
    def fake_status(self, proc):
        return json.loads(proc.status_file.read_text())

    # d2_dev_live 실행
    def start_live(self, extra=None, live_file=None, name='live'):
        params = {'use_sim_time': 'true', 'store_path': str(self.store),
                  'd1_store_dir': str(self.d1_dir), 'live_file': str(live_file or self.live_file),
                  'stats_file': str(self.dir / f'{name}_stats.json'), 'diag_period_s': '2.0'}
        params.update(extra or {})
        args = [self.live_exe, '--ros-args']
        for key, value in params.items():
            args += ['-p', f'{key}:={value}']
        proc = self.spawn(args, name)
        proc.stats_file = Path(params['stats_file'])
        return proc

    # 실패 메시지용 출력 끝부분
    def tails(self):
        parts = []
        for proc in self.procs:
            lines = proc.log_path.read_text(errors='replace').splitlines()[-OUTPUT_TAIL_LINES:]
            parts.append(f'--- {proc.log_path} ---')
            parts.extend(line[:400] for line in lines)
        return '\n'.join(parts)

    # 조건이 참이 될 때까지 대기(원장 읽기 잠금 경합은 다시 시도)
    def wait_for(self, condition, timeout, what):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            for proc in self.procs:
                if not proc.stopped:
                    self.assertIsNone(proc.poll(), f'{what}: 하위 프로세스 종료\n{self.tails()}')
            try:
                last = condition()
            except sqlite3.OperationalError as error:
                last = error
            if last and not isinstance(last, Exception):
                return last
            time.sleep(0.25)
        self.fail(f'{what} 대기 초과({timeout} s): {last}\n{self.tails()}')

    # 노트 코드 목록
    def notes(self, task_id):
        return [payload for kind, payload in read_events(self.store, task_id) if kind == 'Note']

    # 통계 파일 보관(보고용)
    def keep_stats(self, proc, label):
        if proc.stats_file.exists():
            shutil.copy(proc.stats_file, self.stats_dir / f'{label}.json')

    # 1. 설정 거부: 종료 코드 2, D1·원장 파일을 만들지 않거나 Action 호출 없음
    def test_rejects_invalid_configuration(self):
        cases = {
            'mock_mode': {'mode': 'DEVELOPMENT_MOCK', 'live_kinds': '[]'},
            'hold_kind': {'live_kinds': '[ACTUATION,NAVIGATION,HOLD]'},
            'nav_only': {'live_kinds': '[NAVIGATION]'},
            'operational': {'mode': 'OPERATIONAL'},
            'map_revision': {'map_revision': '3'},
            'robot_5': {'robot_ids': '[robot_1,robot_5]'},
            'same_store': {'store_path': str(self.d1_dir / 'robot_1.sqlite')},
            'nav_timeout_low': {'navigation_result_timeout_s': '29.9'},
            'nav_timeout_high': {'navigation_result_timeout_s': '1200.1'},
        }
        for name, extra in cases.items():
            proc = self.start_live(extra, name=name)
            code = proc.wait(timeout=30)
            self.assertEqual(code, 2, f'{name}\n{self.tails()}')
            self.assertIn('시작 거부', proc.log_path.read_text(), name)

    # 2. 4대·2작업 정상 완료와 출력·그래프 확인, 콜백 시간 통계
    def test_two_tasks_four_robots_complete(self):
        fakes = self.start_fakes(behaviors())
        live = self.start_live()
        publisher = self.spawn([self.publisher_exe, '--ros-args', '-p', 'use_sim_time:=true',
                                '-p', 'mode:=DEVELOPMENT_MIXED',
                                '-p', 'live_kinds:=[ACTUATION,NAVIGATION]',
                                '-p', f'store_path:={self.store}',
                                '-p', f'output_topic:={OUTPUT_TOPIC}'], 'publisher')

        def completed():
            tasks = read_tasks(self.store) if self.store.exists() else {}
            states = {t: s['task_state'] for t, s in tasks.items()}
            return states if states and set(states.values()) == {TASK_COMPLETED} else None

        self.wait_for(completed, 90.0, '두 작업 COMPLETED')

        tasks = read_tasks(self.store)
        for task_id, state in tasks.items():
            used = {tuple(pair) for pair in state['evidence_used']}
            self.assertIn(('ACTUATION', 'LIVE'), used, task_id)
            self.assertIn(('NAVIGATION', 'LIVE'), used, task_id)
            self.assertNotIn(('ACTUATION', 'MOCK'), used, task_id)
            self.assertNotIn(('NAVIGATION', 'MOCK'), used, task_id)
            self.assertIn(('LOCAL_TASK', 'MOCK'), used, task_id)
            self.assertEqual(state['inhibit'], [], task_id)
            completed_events = [p for k, p in read_events(self.store, task_id)
                                if k == 'Completed']
            self.assertEqual(len(completed_events), 1, task_id)
        for robot in ROBOTS:
            self.assertEqual(read_d1(self.d1_dir / f'{robot}.sqlite'), ['ARRIVED', 'ARRIVED'],
                             robot)
        status = self.fake_status(fakes)
        self.assertEqual({r: (v['goals'], v['cancels']) for r, v in status.items()},
                         {r: (2, 0) for r in ROBOTS})

        # 출력 노드(읽기 전용)가 /ax/dev/ 아래에 혼합 모드 출처로 낸다
        got = []
        sub = self.node.create_subscription(GroupTaskList, OUTPUT_TOPIC, got.append, STATE_QOS)
        end = time.monotonic() + 10.0
        while time.monotonic() < end and not got:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.destroy_subscription(sub)
        self.assertTrue(got, self.tails())
        self.assertTrue(got[-1].meta.source_id.startswith('d2_dev_mixed'), got[-1].meta.source_id)

        # 그래프: live 노드는 Topic을 발행하지 않는다. 운영 이름·cmd_vel 발행자 없음
        names = dict(self.node.get_node_names_and_namespaces())
        self.assertIn('d2_dev_live', names)
        published = {name for name, _ in self.node.get_publisher_names_and_types_by_node(
            'd2_dev_live', '/')}
        self.assertEqual(published, {'/rosout', '/parameter_events'})
        for topic, _ in self.node.get_topic_names_and_types():
            if 'cmd_vel' in topic or topic.startswith('/ax/fleet'):
                self.assertEqual(self.node.count_publishers(topic), 0, topic)
        for node_name in ('d2_dev_live', 'd2_group_dev_publisher', 'group_dev_publisher'):
            if node_name not in names:
                continue
            for topic, _ in self.node.get_publisher_names_and_types_by_node(node_name, '/'):
                self.assertFalse(topic.startswith('/ax/robot_') or topic.startswith('/ax/fleet'),
                                 (node_name, topic))

        time.sleep(2.5)  # 진단 주기(2 s)의 통계 파일 갱신을 한 번 더 기다린다
        self.assertEqual(self.stop(publisher), 0, self.tails())
        self.assertEqual(self.stop(live), 0, self.tails())
        self.assertEqual(self.stop(fakes), 0, self.tails())
        self.keep_stats(live, 'normal_four_robots')
        stats = json.loads(live.stats_file.read_text())
        self.assertEqual(stats['d1_holds'], {})
        self.assertGreater(stats['skipped_writes'], 0)
        self.assertIn('interval:sub:scan', stats['timing'])

    # 3. 주행 중단·지연: robot_3 중단 → task_live_b 실패 차단, robot_1 4 s 지연에도 task_live_a 완료
    def test_abort_and_delay(self):
        fakes = self.start_fakes(behaviors(robot_1={'mode': 'succeed', 'delay_s': 4.0},
                                           robot_3={'mode': 'abort', 'delay_s': 0.5}))
        live = self.start_live()

        def settled():
            tasks = read_tasks(self.store) if self.store.exists() else {}
            a, b = tasks.get('task_live_a'), tasks.get('task_live_b')
            if a and b and a['task_state'] == TASK_COMPLETED and 'STEP_FAILED' in b['inhibit']:
                return tasks
            return None

        tasks = self.wait_for(settled, 90.0, 'task_live_a 완료·task_live_b 실패')
        self.assertEqual(tasks['task_live_b']['steps']['src_nav_manipulator']['status'], 'FAILED')
        self.assertNotEqual(tasks['task_live_b']['task_state'], TASK_COMPLETED)
        self.assertEqual(read_d1(self.d1_dir / 'robot_3.sqlite'), ['ABORTED'])
        nav_a = tasks['task_live_a']['steps']['src_nav_manipulator']
        self.assertEqual(nav_a['status'], 'SUCCEEDED')
        self.assertGreaterEqual(nav_a['finished_boottime_s'] - nav_a['sent_boottime_s'], 3.5)
        self.assertEqual(self.stop(live), 0, self.tails())
        self.stop(fakes)
        self.keep_stats(live, 'abort_delay')

    # task_live_a만 있는 설정 파일(재시작 시험용)
    def single_task_file(self):
        data = json.loads(self.live_file.read_text())
        data['tasks'] = [t for t in data['tasks'] if t['task_id'] == 'task_live_a']
        data['assignments'] = {'task_live_a': data['assignments']['task_live_a']}
        path = self.dir / 'live_single.json'
        path.write_text(json.dumps(data), encoding='utf-8')
        return path

    # 재시작 공통: 두 주행이 D1 ACTIVE가 될 때까지 진행 후 노드만 SIGINT
    def run_until_active_then_stop(self, live_file, fakes):
        live = self.start_live(live_file=live_file, name='live_before')

        def active():
            return all(read_d1(self.d1_dir / f'{r}.sqlite') == ['ACTIVE']
                       for r in ('robot_1', 'robot_2'))

        self.wait_for(active, 60.0, 'robot_1·2 D1 ACTIVE')
        if os.environ.get('AX_TEST_D2_KILL_BEFORE_RESTART') == 'true':
            live.stopped = True
            live.kill()
            self.assertEqual(live.wait(timeout=10), -signal.SIGKILL)
        else:
            self.assertEqual(self.stop(live), 0, self.tails())
        status = self.fake_status(fakes)
        self.assertEqual((status['robot_1']['goals'], status['robot_2']['goals']), (1, 1))

    # 4. 재시작(Nav2 goal 진행 중 → GetResult 무응답): 기한 노트 뒤 늦은 응답으로 RECONCILED
    def test_restart_reconcile_timeout_then_late_result(self):
        hang = {'mode': 'hang', 'hang_s': 20.0}
        fakes = self.start_fakes(behaviors(robot_1=hang, robot_2=hang))
        live_file = self.single_task_file()
        self.run_until_active_then_stop(live_file, fakes)

        live = self.start_live({'reconcile_timeout_s': '3.0'}, live_file=live_file,
                               name='live_after')

        def timed_out():
            robots = {n['detail']['robot_id'] for n in self.notes('task_live_a')
                      if n['code'] == 'RECONCILE_TIMEOUT'}
            return robots if robots == {'robot_1', 'robot_2'} else None

        self.wait_for(timed_out, 30.0, 'RECONCILE_TIMEOUT 2건')
        state = read_tasks(self.store)['task_live_a']
        self.assertIn('RESTORED_UNRECONCILED', state['inhibit'])
        for key in ('src_nav_manipulator', 'src_nav_transporter'):
            self.assertEqual(state['steps'][key]['status'], 'UNCERTAIN', key)

        def reconciled():
            notes = [n for n in self.notes('task_live_a') if n['code'] == 'RECONCILED']
            return notes if len(notes) == 2 else None

        notes = self.wait_for(reconciled, 40.0, '늦은 응답 RECONCILED 2건')
        for note in notes:
            self.assertEqual((note['detail']['state'], note['detail']['late']), ('ARRIVED', True))

        state = read_tasks(self.store)['task_live_a']
        for key in ('src_nav_manipulator', 'src_nav_transporter'):
            run = state['steps'][key]
            self.assertEqual(run['status'], 'UNCERTAIN', key)
            self.wait_for(lambda key=key: read_tasks(self.store)['task_live_a']['steps'][key]
                          ['outcome'] == 1, 5.0, f'{key} 늦은 결과 기록')
        self.assertIn('RESTORED_UNRECONCILED', read_tasks(self.store)['task_live_a']['inhibit'])
        kinds = [k for k, _ in read_events(self.store, 'task_live_a')]
        self.assertEqual((kinds.count('AssignRoles'), kinds.count('StartTask')), (1, 1))
        status = self.fake_status(fakes)
        self.assertEqual((status['robot_1']['goals'], status['robot_2']['goals']), (1, 1))
        self.assertEqual(self.stop(live), 0, self.tails())
        self.stop(fakes)
        for path in (self.store, *(self.d1_dir / f'{robot}.sqlite' for robot in ROBOTS)):
            db = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
            try:
                self.assertEqual(db.execute('PRAGMA journal_mode').fetchone()[0], 'wal')
                self.assertEqual(db.execute('PRAGMA integrity_check').fetchone()[0], 'ok')
            finally:
                db.close()
        self.keep_stats(live, 'restart_timeout')

    # 5. 재시작(Nav2도 재시작해 goal 없음): GetResult 응답은 오지만 원장 불변 → INCONCLUSIVE 3회 → GAVE_UP
    def test_restart_with_lost_nav2_goals_gives_up(self):
        hang = {'mode': 'hang', 'hang_s': 60.0}
        fakes = self.start_fakes(behaviors(robot_1=hang, robot_2=hang))
        live_file = self.single_task_file()
        self.run_until_active_then_stop(live_file, fakes)
        self.stop(fakes)

        fresh = self.start_fakes(behaviors(), name='fakes_fresh')
        live = self.start_live({'reconcile_timeout_s': '3.0'}, live_file=live_file,
                               name='live_after')

        def gave_up():
            codes = [n['code'] for n in self.notes('task_live_a')]
            return codes if codes.count('RECONCILE_GAVE_UP') == 2 else None

        codes = self.wait_for(gave_up, 60.0, 'RECONCILE_GAVE_UP 2건')
        self.assertEqual(codes.count('RECONCILE_INCONCLUSIVE'), 6)
        state = read_tasks(self.store)['task_live_a']
        for key in ('src_nav_manipulator', 'src_nav_transporter'):
            self.assertEqual(state['steps'][key]['status'], 'UNCERTAIN', key)
            self.assertEqual(state['steps'][key]['outcome'], -1, key)
        status = self.fake_status(fresh)
        self.assertEqual(sum(v['goals'] for v in status.values()), 0)
        self.assertEqual(self.stop(live), 0, self.tails())
        self.stop(fresh)


if __name__ == '__main__':
    unittest.main()
