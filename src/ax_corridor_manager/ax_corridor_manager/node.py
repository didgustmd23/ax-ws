"""공통 ROS 타입으로 통로 허가를 제공하며 주행이나 안전 게이트를 직접 명령하지 않습니다."""

import math
import os
from pathlib import Path
import sqlite3
import uuid

from ament_index_python.packages import get_package_share_directory
from ax_corridor_manager.manager import boottime, CorridorManager
from ax_corridor_manager.policy import load_policy
from ax_corridor_manager.task_inputs import checked_task_topic, OPERATIONAL_TASK_TOPIC
from ax_environment.regions import parse_regions
from ax_interfaces.msg import ActuationState, CorridorObservationList, CorridorState
from ax_interfaces.msg import CorridorStateList, GroupTaskList
from ax_interfaces.srv import ReleaseCorridor, RequestCorridorEntry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

STATE_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


def recent_robot_x(buffer, robot, now_ns):
    """Read the robot's map x from a valid transform less than a second old."""
    if now_ns <= 0:
        return None
    frame = f'{robot}/base_link'
    try:
        pose = buffer.lookup_transform('map', frame, Time())
        if Time.from_msg(pose.header.stamp).nanoseconds > now_ns:
            # AMCL can broadcast ahead of now. Ask TF for a pose at now instead.
            pose = buffer.lookup_transform('map', frame, Time(nanoseconds=now_ns))
    except TransformException:
        return None
    sample = Time.from_msg(pose.header.stamp).nanoseconds
    x = pose.transform.translation.x
    if math.isfinite(x) and sample > 0 and 0 <= now_ns - sample < 1_000_000_000:
        return x
    return None


def stop_evidence_remaining(meta, now_ns):
    """A4 Schema 2의 식별·유효성·정규 시각을 검사해 남은 300ms 수명을 반환합니다."""
    # 공백 문자열도 식별자로 인정하지 않는다. 출처 문자열 검사는 노드 인증을 대신하지 않는다.
    if (
        meta.schema_version != 2
        or not meta.source_id.strip()
        or not meta.source_session_id.strip()
        or meta.revision == 0
        or not meta.valid
    ):
        return 0.0
    stamp = meta.header.stamp
    # sec에 합산하면 정상 시각처럼 보일 수 있는 비정규 nanosec도 먼저 거절한다.
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000 or now_ns <= 0:
        return 0.0
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    age_ns = now_ns - stamp_ns
    # float 초에서 100 - 99.7은 0.3보다 작게 보일 수 있다. 만료 경계는 정수 ns로 판정한다.
    if stamp_ns <= 0 or not 0 <= age_ns < 300_000_000:
        return 0.0
    return (300_000_000 - age_ns) / 1_000_000_000


class CorridorNode(Node):
    """영속 통로 상태와 공통 계약의 허가 및 해제 서비스를 제공합니다."""

    # 기존 공통 타입으로 B3·A4·D2와 연결합니다. 바퀴나 팔에 직접 명령하지 않습니다.

    def __init__(self):
        # 역할: 설정과 내부 상태를 준비합니다.
        super().__init__('corridor_manager')
        self.robots = tuple(self.declare_parameter('robot_ids', ['robot_1', 'robot_2']).value)
        self.fleet_tasks_topic = checked_task_topic(
            self.declare_parameter('fleet_tasks_topic', OPERATIONAL_TASK_TOPIC).value
        )
        default_regions = (
            Path(get_package_share_directory('ax_environment'))
            / 'config/ax_warehouse_regions.json'
        )
        region_path = self.declare_parameter('regions_file', '').value or str(default_regions)
        regions_data = Path(region_path).read_bytes()
        regions = parse_regions(regions_data.decode('utf-8'))
        policy_file = self.declare_parameter(
            'grant_policy_file', '', ParameterDescriptor(read_only=True)
        ).value
        permitted_corridors, entry_rules, self.emergency_destinations = load_policy(
            policy_file,
            regions_data,
            regions,
            use_sim_time=self.get_parameter('use_sim_time').value,
            task_topic=self.fleet_tasks_topic,
        )
        corridors = [item['id'] for item in regions['regions'] if item['kind'] == 'corridor']
        self.entry_bounds = {
            item['id']: (item['bounds'][0], item['bounds'][2])
            for item in regions['regions']
            if item['id'] in entry_rules
        }
        if self.entry_bounds:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        ros_home = Path(os.environ.get('ROS_HOME', str(Path.home() / '.ros')))
        default_database = str(ros_home / 'ax_corridor_manager/corridors.sqlite3')
        database = self.declare_parameter('database', '').value
        if regions.get('simulation_only', False):
            if not database or Path(database).resolve() == Path(default_database).resolve():
                raise ValueError('Gazebo B3 regions require a separate D3 database')
            if (
                not self.get_parameter('use_sim_time').value
                or self.fleet_tasks_topic == OPERATIONAL_TASK_TOPIC
            ):
                raise ValueError('Gazebo B3 regions require sim time and a development task topic')
        self.manager = CorridorManager(
            database or default_database,
            corridors,
            self.robots,
            enabled=regions['approved'],
            grant_policy_approved=bool(permitted_corridors),
            grant_corridors=permitted_corridors or None,
            entry_rules=entry_rules,
        )
        if permitted_corridors:
            self.get_logger().info(
                f'통로 허가 정책 적용: {policy_file} ({", ".join(permitted_corridors)})'
            )
        else:
            self.get_logger().warning('통로 허가 정책 미승인: 새 허가 발급 보류, 기존 원장 보존')
        if self.fleet_tasks_topic != OPERATIONAL_TASK_TOPIC:
            self.get_logger().info(f'D2 개발 작업 목록 연결: {self.fleet_tasks_topic}')
        # 연동 시험 통과와 정책 승인은 별개입니다. 상대가 연결됐다고 보류를 자동 해제하지 않습니다.
        self.session = uuid.uuid4().hex
        self.sources = {}
        self.retired = {}
        self.pending_observations = {}
        self.io_failed = False
        self.last_state_key = None
        self.last_state_time = float('-inf')
        self.publisher = self.create_publisher(
            CorridorStateList, '/ax/fleet/corridor/state', STATE_QOS
        )
        self._input_handles = []
        for robot in self.robots:
            self._input_handles.extend(
                [
                    self.create_subscription(
                        CorridorObservationList,
                        f'/ax/{robot}/perception/corridor_observation',
                        lambda message, key=robot: self.on_observation(message, key),
                        STATE_QOS,
                    ),
                    self.create_subscription(
                        ActuationState,
                        f'/ax/{robot}/safety/actuation_state',
                        lambda message, key=robot: self.on_stop(message, key),
                        STATE_QOS,
                    ),
                ]
            )
        self._input_handles.append(
            self.create_subscription(
                GroupTaskList, self.fleet_tasks_topic, self.on_tasks, STATE_QOS
            )
        )
        self.create_service(
            RequestCorridorEntry, '/ax/fleet/corridor/request_entry', self.on_request
        )
        self.create_service(ReleaseCorridor, '/ax/fleet/corridor/release', self.on_release)
        # 안전 관련 관측은 sim time 정지 중에도 벽시계 무수신 기한을 넘기면 무효입니다.
        self.create_timer(0.2, self.publish_state, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def remaining(self, meta, ttl):
        # 수신했다는 사실만으로 신선한 정보는 아닙니다. 원본 시각·출처·유효성을 함께 검사합니다.
        # 역할: 입력이나 권한의 유효기한까지 남은 시간을 계산합니다.
        now = self.get_clock().now().nanoseconds
        stamp = meta.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            return 0.0
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = now - stamp_ns
        lifetime = ttl * 1_000_000_000
        if (
            not meta.valid
            or not meta.source_session_id
            or meta.revision == 0
            or now <= 0
            or stamp_ns <= 0
            or not 0 <= age < lifetime
        ):
            return 0.0
        return (lifetime - age) / 1_000_000_000

    def ordered(self, key, meta):
        # 역할: 대체된 세션과 역순 수정 번호를 걸러냅니다.
        session, revision = meta.source_session_id, meta.revision
        if session in self.retired.setdefault(key, set()):
            return False
        previous = self.sources.get(key)
        if previous and session == previous[0] and revision < previous[1]:
            return False
        if previous and previous[0] != session:
            self.retired[key].add(previous[0])
        self.sources[key] = (session, revision)
        return True

    def observed_entry_sides(self, robot):
        """Find the end of each corridor from the robot's fresh map transform."""
        x = recent_robot_x(self.tf_buffer, robot, self.get_clock().now().nanoseconds)
        if x is None:
            return {}
        return {
            corridor: 'west' if x < west else 'east'
            for corridor, (west, east) in self.entry_bounds.items()
            if x < west or x > east
        }

    def on_observation(self, message, robot):
        # 목록과 각 통로의 로봇 번호·유효성을 모두 확인한 뒤 점유 판정에 전달합니다.
        # 역할: 통로 관측의 로봇과 출처 및 최신성을 검사해 원장에 반영합니다.
        if message.robot_id != robot:
            return
        meta = message.meta
        clock = self.get_clock()
        stamp = meta.header.stamp
        now_ns = clock.now().nanoseconds
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        # The observation and /clock may arrive in either order in Gazebo.
        if (
            clock.ros_time_is_active
            and now_ns > 0
            and 0 < stamp_ns - now_ns <= 100_000_000
            and stamp.sec >= 0
            and 0 <= stamp.nanosec < 1_000_000_000
            and meta.valid
            and meta.schema_version == 1
            and meta.source_id == 'b3_corridor_observer'
            and meta.header.frame_id == 'map'
            and meta.source_session_id
            and meta.revision
            and message.observations
            and all(row.position_valid and row.meta.valid for row in message.observations)
        ):
            queued = self.pending_observations.get(robot)
            if queued is None or stamp_ns > queued[1]:
                self.pending_observations[robot] = (message, stamp_ns, boottime())
            return
        self.pending_observations.pop(robot, None)
        self._apply_observation(message, robot)
        self.publish_state()

    def _apply_observation(self, message, robot, maximum_lifetime=1.0):
        """Apply matching B3 evidence with its remaining original lifetime."""
        duration = min(self.remaining(message.meta, 1.0), maximum_lifetime)
        if self.entry_bounds and (
            message.meta.source_id != 'b3_corridor_observer'
            or message.meta.header.frame_id != 'map'
            or message.meta.schema_version != 1
        ):
            duration = 0.0
        states = {}
        for observation in message.observations:
            lifetime = self.remaining(observation.meta, 1.0)
            if (
                observation.robot_id != robot
                or observation.corridor_id in states
                or observation.meta.source_session_id != message.meta.source_session_id
            ):
                duration = 0.0
            duration = min(duration, lifetime)
            states[observation.corridor_id] = (observation.observation, observation.position_valid)
        if duration > 0 and not self.ordered(('observation', robot), message.meta):
            return
        sides = self.observed_entry_sides(robot) if self.entry_bounds and duration > 0 else {}
        try:
            self.manager.observe(robot, states, duration, entry_sides=sides)
        except sqlite3.Error:
            self.io_failed = True

    def _flush_observations(self):
        """Apply queued Gazebo observations once their clock is available."""
        now_ns, received_now = self.get_clock().now().nanoseconds, boottime()
        for robot, (message, stamp, received) in tuple(self.pending_observations.items()):
            left = 1.0 - (received_now - received)
            if left <= 0 or stamp <= now_ns:
                del self.pending_observations[robot]
                if left > 0:
                    self._apply_observation(message, robot, left)

    def on_stop(self, message, robot):
        # 정지 요청이 아니라 A4의 STOPPED와 실제 속도 한계 확인을 사용합니다.
        # 새 A4의 정지 역할·피드백 검증을 여기서 대신하지 않는다. UNKNOWN을 STOPPED로 바꿔 받지 않는다.
        # 역할: 신선한 정지 상태와 실제 속도 한계를 함께 확인합니다.
        if message.robot_id != robot:
            return
        duration = stop_evidence_remaining(message.meta, self.get_clock().now().nanoseconds)
        # 잘못된 메타는 이전 정지 증거를 지우되, 정상 세션의 revision 이력을 교체하지 않는다.
        if duration <= 0:
            self.manager.stopped(robot, False, 0.0)
            return
        if not self.ordered(('stop', robot), message.meta):
            return
        speeds = (message.linear_speed, message.angular_speed, message.max_joint_speed)
        # drive_allowed/arm_allowed는 명령 허가다. 둘 다 False여도 실측 STOPPED일 수 있다.
        # 만료 메시지는 기한만 0으로 두지 않고 정지 플래그도 내려 내부 상태를 일관되게 만든다.
        stopped = (
            duration > 0
            and message.state == ActuationState.STOPPED
            and all(math.isfinite(value) and value >= 0 for value in speeds)
            and speeds[0] <= 0.01
            and speeds[1] <= 0.02
            and speeds[2] <= 0.01
        )
        self.manager.stopped(robot, stopped, duration)

    def on_tasks(self, message):
        # 실행 가능한 배정만 사용합니다. 보류·연기·미배정 작업으로 새 통로 허가를 내지 않습니다.
        # 역할: 보류나 연기 상태가 아닌 현재 배정 로봇을 추립니다.
        duration = self.remaining(message.meta, 3.0)
        if duration > 0 and not self.ordered(('tasks', ''), message.meta):
            return
        eligible = set()
        destinations = {}
        for task in message.tasks:
            if (
                task.state in (task.ASSIGNED, task.RUNNING)
                and task.assignment_generation > 0
                and not task.hold_ids
                and not task.deferred
            ):
                for robot in (task.manipulator_robot_id, task.transporter_robot_id):
                    if robot:
                        eligible.add(robot)
                        destinations.setdefault(robot, []).append(task.destination_location_id)
        emergency = {
            robot
            for robot, locations in destinations.items()
            if len(locations) == 1 and locations[0] in self.emergency_destinations
        }
        self.manager.assign(eligible, duration, emergency_robots=emergency)

    def _service(self, method, arguments, reply):
        # 장부 오류는 허용으로 처리하지 않습니다. 장애를 고정하고 상태도 무효로 알립니다.
        # 역할: 원장 판정을 서비스 응답에 옮기고 저장 오류를 무효 상태로 고정합니다.
        try:
            self._flush_observations()
            if self.io_failed:
                raise sqlite3.OperationalError('ledger fault is latched')
            result = method(*arguments)
            for key, value in result.items():
                setattr(reply, key, value)
        except sqlite3.Error:
            self.io_failed = True
            reply.reason_code = 'CORRIDOR_LEDGER_FAILED'
        self.publish_state()
        return reply

    def on_request(self, request, reply):
        # 역할: 통로 진입 요청을 원장의 허가 판정으로 전달합니다.
        return self._service(
            self.manager.request,
            (request.corridor_id, request.robot_id, request.request_id),
            reply,
        )

    def on_release(self, request, reply):
        # 역할: 통로 해제 요청을 원장의 소유권 및 이탈 검사로 전달합니다.
        return self._service(
            self.manager.release,
            (request.corridor_id, request.robot_id, request.grant_id, request.request_id),
            reply,
        )

    def publish_state(self):
        # 현재 owner/grant와 영속 revision을 게시합니다. 허가 응답만으로 실제 점유를 확정하지 않습니다.
        # 역할: 통로 내용 변경 시 또는 마지막 발행 1초 뒤 상태를 게시합니다.
        self._flush_observations()
        message = CorridorStateList()
        try:
            revision, rows = self.manager.snapshot()
        except sqlite3.Error:
            self.io_failed = True
            revision, rows = 0, []
        message.meta.header.stamp = self.get_clock().now().to_msg()
        message.meta.schema_version = 1
        message.meta.source_id = 'd3_corridor_manager'
        message.meta.source_session_id = self.session
        message.meta.revision = revision
        now = self.get_clock().now().nanoseconds
        message.meta.valid = (
            self.manager.enabled
            and self.manager.grant_policy_approved
            # 영역 승인·유효한 시계만으로 미합의 정책을 활성화하지 않습니다.
            and not self.io_failed
            and now > 0
        )
        message.meta.validity_reason = (
            ''
            if message.meta.valid
            else (
                'CORRIDOR_LEDGER_FAILED'
                if self.io_failed
                else (
                    'REGIONS_NOT_APPROVED'
                    if not self.manager.enabled
                    else (
                        'AUTHORITY_INVALID'
                        if not self.manager.grant_policy_approved
                        else 'CLOCK_INVALID'
                    )
                )
            )
        )
        for row in rows:
            state = CorridorState()
            state.corridor_id = row['id']
            state.state = row['state']
            state.owner_robot_id = row['owner']
            state.active_grant_id = row['grant_id']
            state.corridor_revision = row['revision']
            message.corridors.append(state)
        # 0.2초 타이머는 만료 감시용입니다. 발행은 변경 시와 마지막 발행 1초 뒤에만 합니다.
        key = (revision, message.meta.valid, message.meta.validity_reason)
        # 시뮬레이션이 멈춰도 재발행 간격은 실제 경과 시간으로 판단합니다.
        steady_now = boottime()
        if key == self.last_state_key and steady_now - self.last_state_time < 1.0:
            return
        self.publisher.publish(message)
        self.last_state_key = key
        self.last_state_time = steady_now

    def destroy_node(self):
        # 역할: 노드가 소유한 원장을 닫고 상위 노드를 정리합니다.
        self.manager.close()
        return super().destroy_node()


def main(args=None):
    # 역할: 실행 인자를 받아 노드를 시작하고 종료 시 자원을 정리합니다.
    rclpy.init(args=args)
    node = CorridorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
