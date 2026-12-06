"""d2_dev_live ROS 시험용 가짜 상대(하위 프로세스): /clock, Nav2 NavigateToPose 서버, A4·위치·scan 발행.

실제 Nav2·A4·B2·LiDAR가 아니다. cmd_vel·팔·공구 명령을 내지 않는다.
- /clock: time.monotonic 기반 단조 증가(200 Hz). 모든 stamp는 마지막으로 낸 /clock 값에서 STAMP_BACK_S만큼
  과거로 찍는다(수신 측 sim 시각보다 미래가 되지 않게).
- Nav2: 로봇마다 /ax/<robot>/navigate_to_pose. 행동 mode: succeed(delay_s 뒤 성공), abort(delay_s 뒤 중단),
  hang(hang_s 뒤 성공, 그동안 GetResult 응답 없음). 취소 요청은 받아들인다.
- A4: /ax/<robot>/safety/actuation_state(Schema 2, source a4_safety_gate, 20 Hz). 주행 goal 실행 중은
  RUNNING(1), 아니면 STOPPED(4). revision은 상태가 바뀔 때만 1 증가. 허가 필드는 모두 거짓.
- 위치: /ax/<robot>/localization/health(OK, 10 Hz),
  scan: /ax/<robot>/sensors/{front,rear}_lidar/scan_filtered
  (scan_hz, 기본 10 Hz, ranges 개수 scan_points).
- status_file에 로봇별 받은 goal 수·취소 수를 0.2 s마다 쓴다.
사용: python3 d2_live_fakes.py '<설정 JSON>'  설정: {"robots": {"robot_1": {"mode": "succeed", ...}},
"status_file": "...", "scan_hz": 10, "scan_points": 360}
"""
import json
import sys
import threading
import time
import uuid
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus  # noqa: F401 - 상태 상수 참고용
from ax_interfaces.msg import ActuationState, LocalizationHealth
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock as SteadyClock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan

CLOCK_PERIOD_S = 0.005
CLOCK_START_S = 1000.0
STAMP_BACK_S = 0.05
STATE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST, depth=1)


class MonotonicClock:
    """시스템 시계 역행과 무관한 시험 시각. 별도 스레드가 /clock을 낸다."""

    # 발행자·기준 시각
    def __init__(self, node):
        self.pub = node.create_publisher(Clock, '/clock', 10)
        self.mono0 = time.monotonic()
        self.last_ns = 0
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    # 발행 반복
    def _run(self):
        while not self.stop_event.is_set():
            ns = int((CLOCK_START_S + time.monotonic() - self.mono0) * 1e9)
            msg = Clock()
            msg.clock.sec, msg.clock.nanosec = divmod(ns, 1_000_000_000)
            self.pub.publish(msg)
            with self.lock:
                self.last_ns = ns
            self.stop_event.wait(CLOCK_PERIOD_S)

    # stamp(마지막 /clock보다 STAMP_BACK_S 과거)
    def stamp(self):
        with self.lock:
            ns = max(1, self.last_ns - int(STAMP_BACK_S * 1e9))
        msg = Clock().clock
        msg.sec, msg.nanosec = divmod(ns, 1_000_000_000)
        return msg

    # 시작(첫 값까지 대기)
    def start(self):
        self.thread.start()
        while True:
            with self.lock:
                if self.last_ns:
                    return
            time.sleep(0.001)

    # 정지
    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=5.0)


class FakeRobot:
    """로봇 하나의 가짜 Nav2 서버·A4·위치·scan."""

    # 발행자·Action 서버 준비
    def __init__(self, node, clock, robot, behavior, group, scan_points):
        self.node, self.clock, self.robot = node, clock, robot
        self.behavior = behavior
        self.session = uuid.uuid4().hex
        self.revision = 0
        self.last_state = None
        self.moving = 0
        self.goals = 0
        self.cancels = 0
        self.lock = threading.Lock()
        root = f'/ax/{robot}'
        self.actuation = node.create_publisher(ActuationState, root + '/safety/actuation_state',
                                               STATE_QOS)
        self.health = node.create_publisher(LocalizationHealth, root + '/localization/health',
                                            STATE_QOS)
        self.scans = {source: node.create_publisher(
            LaserScan, f'{root}/sensors/{source}_lidar/scan_filtered', qos_profile_sensor_data)
            for source in ('front', 'rear')}
        self.scan_points = scan_points
        self.server = ActionServer(node, NavigateToPose, root + '/navigate_to_pose',
                                   execute_callback=self._execute, goal_callback=self._goal,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=group)

    # goal 수락(항상)
    def _goal(self, _request):
        with self.lock:
            self.goals += 1
        return GoalResponse.ACCEPT

    # goal 실행: 행동에 따라 대기 후 성공·중단. 실행 중에는 A4가 RUNNING
    def _execute(self, handle):
        mode = self.behavior.get('mode', 'succeed')
        wait_s = self.behavior.get('hang_s' if mode == 'hang' else 'delay_s', 0.5)
        with self.lock:
            self.moving += 1
        try:
            end = time.monotonic() + wait_s
            while time.monotonic() < end:
                if handle.is_cancel_requested:
                    with self.lock:
                        self.cancels += 1
                    handle.canceled()
                    return NavigateToPose.Result()
                time.sleep(0.01)
        finally:
            with self.lock:
                self.moving -= 1

        result = NavigateToPose.Result()
        if mode == 'abort':
            result.error_code = 1
            result.error_msg = 'FAKE_ABORT'
            handle.abort()
        else:
            handle.succeed()
        return result

    # 공통 meta
    def _meta(self, meta, stamp, revision):
        meta.header.stamp = stamp
        meta.schema_version = 2
        meta.source_session_id = self.session
        meta.revision = revision
        meta.valid = True

    # A4 정지 상태 발행(20 Hz)
    def publish_actuation(self):
        with self.lock:
            state = ActuationState.RUNNING if self.moving else ActuationState.STOPPED
        if state != self.last_state:
            self.revision += 1
            self.last_state = state
        msg = ActuationState()
        self._meta(msg.meta, self.clock.stamp(), self.revision)
        msg.meta.source_id = 'a4_safety_gate'
        msg.robot_id = self.robot
        msg.state = state
        msg.drive_allowed = False
        msg.arm_allowed = False
        self.actuation.publish(msg)

    # 위치 상태 발행(10 Hz)
    def publish_health(self, revision):
        msg = LocalizationHealth()
        self._meta(msg.meta, self.clock.stamp(), revision)
        msg.meta.source_id = 'fake_b2'
        msg.robot_id = self.robot
        msg.state = LocalizationHealth.OK
        self.health.publish(msg)

    # 전·후방 scan 발행
    def publish_scans(self):
        stamp = self.clock.stamp()
        for source, pub in self.scans.items():
            msg = LaserScan()
            msg.header.stamp = stamp
            msg.header.frame_id = f'{self.robot}/{source}_lidar_link'
            msg.angle_min, msg.angle_max = -3.14, 3.14
            msg.angle_increment = 6.28 / self.scan_points
            msg.range_min, msg.range_max = 0.1, 30.0
            msg.ranges = [5.0] * self.scan_points
            pub.publish(msg)


# 진입점: 설정 JSON 인자 하나
def main():
    config = json.loads(sys.argv[1])
    rclpy.init()
    node = Node('d2_live_fakes')
    clock = MonotonicClock(node)
    clock.start()
    group = ReentrantCallbackGroup()
    robots = {robot: FakeRobot(node, clock, robot, behavior, group,
                               config.get('scan_points', 360))
              for robot, behavior in config['robots'].items()}
    counter = {'health': 0}
    status_file = Path(config['status_file'])

    # 위치 상태 10 Hz(revision은 발행마다 증가)
    def health():
        counter['health'] += 1
        for fake in robots.values():
            fake.publish_health(counter['health'])

    # 상태 파일 쓰기
    def status():
        data = {robot: {'goals': fake.goals, 'cancels': fake.cancels, 'moving': fake.moving}
                for robot, fake in robots.items()}
        temp = status_file.with_suffix('.tmp')
        temp.write_text(json.dumps(data), encoding='utf-8')
        temp.replace(status_file)

    # 발행 타이머는 STEADY 시계(시스템 시계 역행에 흔들리지 않게)
    steady = SteadyClock(clock_type=ClockType.STEADY_TIME)
    node.create_timer(0.05, lambda: [fake.publish_actuation() for fake in robots.values()],
                      clock=steady)
    node.create_timer(0.1, health, clock=steady)
    node.create_timer(1.0 / config.get('scan_hz', 10.0),
                      lambda: [fake.publish_scans() for fake in robots.values()], clock=steady)
    node.create_timer(0.2, status, clock=steady)

    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        clock.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
