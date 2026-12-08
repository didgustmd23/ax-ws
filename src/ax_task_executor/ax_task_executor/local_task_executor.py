"""
로컬 작업 실행기: 모의 적재 확인, 조건부 실제 팔 후퇴와 상태 기반 lease 확인.

설계 11.1절에 따라 lease 확인을 Action 대기·실행 기록 쓰기와 다른 콜백 그룹으로 분리한다.
- lease(기본 lease_mode=reentrant): 같은 노드의 Reentrant 그룹. 요청 직렬 처리(계약 5.2절)는
  콜백 그룹이 아니라 LeaseLedger.lock + SQLite BEGIN IMMEDIATE가 보장한다(동시에 둘 이상 기록하지 않음).
  비교용: lease_mode=mutex(같은 노드의 MutuallyExclusive 그룹), dedicated(전용 노드 + 단일 스레드 실행기).
  2026-11-12 비교(WAL 이전)에서 mutex는 4/6, dedicated는 2/8 회차에 0.8~2.5 s 지연, reentrant는 0/8이었다.
- Action 그룹(Reentrant): Goal 수락·취소·실행과 실행 대기 타이머. 공유 값은 ExecutorState 잠금으로 보호한다.
- 상태 그룹(MutuallyExclusive): RobotTaskStatus 1 Hz 재발행 타이머.
MultiThreadedExecutor(파라미터 threads, 기본 4)가 세 그룹을 돌린다(dedicated면 lease는 별도 스레드).

잠금 순서(교착 방지): 운영 권한은 RuntimeAuthority → LeaseLedger 순서로 잡는다.
- ExecutorState.lock: 사전·집합 갱신만(잎 잠금). 안에서 SQLite·ROS 호출·await 없음.
- ExecutionStore.lock·LeaseLedger.lock: 각자의 SQLite 트랜잭션만. 안에서 ROS 호출·await 없음.
- 상태 메시지 잠금(MockExecutor._status_lock): 메시지 계산·교체만, 발행은 잠금 밖.

모의 실행·lease·실제 후퇴 원장은 서로 분리한다. 실제 후퇴 원장은 기본 실행 원장 경로에
.operational.sqlite3를 붙이며, 미완료 실행은 재시작 때 자동 재전송하지 않는다.
기본 RuntimeAuthority는 배정·활성 Goal·lease를 검사한다. 실제 dispatcher의 등록이 없으면 거절한다.
DevPolicyAuthority(dev_allow | dev_deny)는 명시적으로 선택하는 개발 시험 모드다.
운영 권한 잠금은 RuntimeAuthority → LeaseLedger 순서로 잡으며, 검사와 수락 커밋을 철회와 직렬화한다.
"""
import sqlite3
import threading
import time
from uuid import uuid4

from ax_interfaces.action import ExecuteLocalTask
from ax_interfaces.msg import AssignmentCheckRequest, AssignmentCheckResponse
from ax_interfaces.srv import CheckCommandLease
from ax_task_executor.arm_retraction import ArmRetractionObserver
from ax_task_executor.assignment_monitor import AssignmentMonitor
from ax_task_executor.executor_state import ExecutorState
from ax_task_executor.lease_check import (
    default_lease_db, DevPolicyAuthority, fill_lease_reply,
    LEASE_SERVICE_QOS, LeaseChecker, LeaseLedger)
from ax_task_executor.lease_topics import LeaseTopics
from ax_task_executor.manipulation_dispatcher import ManipulationDispatcher
from ax_task_executor.mock_executor import execute_action_name, MockExecutor
from ax_task_executor.operational_retract import OPERATIONAL_KINDS, OperationalRetract
from ax_task_executor.runtime_authority import RuntimeAuthority
from ax_task_executor.status_contract import make_unassigned_mock_idle
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

# 이 실행 파일의 노드 이름과 lease 전용 노드 이름(dedicated 모드)
NODE_NAME = 'local_task_executor'
LEASE_NODE_NAME = 'local_task_executor_lease'
LEASE_MODES = ('reentrant', 'mutex', 'dedicated')


# 로봇의 lease 확인 서비스 경로(계약 4.3절)
def lease_service_name(robot_id):
    # 역할: 로봇별 명령 권한 확인 서비스 경로를 만듭니다.
    return f'/ax/{robot_id}/executor/lease/check_command'


class LocalTaskExecutor(MockExecutor):
    """모의 작업은 기존 로직으로, 승인된 실제 후퇴는 별도 dispatcher로 처리합니다."""

    # 콜백 그룹·공유 상태·lease 원장을 준비하고 같은 이름의 다른 서버가 있으면 거절한다
    def __init__(self):
        # 역할: 설정과 내부 상태를 준비합니다.
        state = ExecutorState()
        super().__init__(NODE_NAME, action_group=ReentrantCallbackGroup(),
                         status_group=MutuallyExclusiveCallbackGroup(), state=state)

        self.declare_parameter('threads', 4)
        self.declare_parameter('policy', 'operational')
        self.declare_parameter('deny_reason', 'LEASE_EXPIRED')
        self.declare_parameter('valid_for_s', 2.0)
        self.declare_parameter('lease_db', '')
        # 시작 시 같은 서비스·Action 이름을 가진 다른 노드를 찾는 시간(s). 0이면 확인하지 않는다.
        self.declare_parameter('name_check_s', 1.0)
        self.declare_parameter('lease_mode', 'reentrant')
        # 후퇴 자세는 모델별 승인값을 명시해야 한다. 기본값으로 완료를 만들지 않는다.
        self.declare_parameter('retraction_pose_approved', False,
                               descriptor=ParameterDescriptor(read_only=True))
        self.declare_parameter('retraction_joint_names', rclpy.Parameter.Type.STRING_ARRAY,
                               descriptor=ParameterDescriptor(read_only=True))
        self.declare_parameter('retraction_joint_positions', rclpy.Parameter.Type.DOUBLE_ARRAY,
                               descriptor=ParameterDescriptor(read_only=True))
        self.declare_parameter('retraction_position_tolerance_rad', 0.02,
                               descriptor=ParameterDescriptor(read_only=True))
        self.arm_retraction = ArmRetractionObserver(
            self.get_parameter_or('retraction_joint_names').value or (),
            self.get_parameter_or('retraction_joint_positions').value or (),
            self.get_parameter('retraction_pose_approved').value,
            self.get_parameter('retraction_position_tolerance_rad').value)
        self.arm_joint_subscription = self.create_subscription(
            JointState, f'/ax/{self.robot_id}/joint_states', self.on_arm_joint_state,
            qos_profile_sensor_data, callback_group=MutuallyExclusiveCallbackGroup())

        if int(self.get_parameter('threads').value) < 2:
            raise ValueError('threads must be >= 2 (Action·상태 콜백을 함께 처리)')

        self.lease_mode = self.get_parameter('lease_mode').value

        if self.lease_mode not in LEASE_MODES:
            raise ValueError('lease_mode must be one of ' + ', '.join(LEASE_MODES))

        path = self.get_parameter('lease_db').value or default_lease_db(self.robot_id)
        self.ledger = LeaseLedger(path, self.robot_id)
        policy = self.get_parameter('policy').value
        # 기본 operational은 실제 등록 상태를 검사합니다. dev_*는 명시적으로 고르는 시험 모드입니다.
        authority = (RuntimeAuthority(self.robot_id) if policy == 'operational' else
                     DevPolicyAuthority(policy, self.get_parameter('deny_reason').value))
        self.authority = authority
        self.checker = LeaseChecker(
            self.robot_id, authority.policy, getattr(authority, 'deny_reason', ''),
            self.get_parameter('valid_for_s').value, self.ledger,
            authority=authority, state=state)

        # lease 서비스를 둘 노드와 콜백 그룹(모드별)
        self.lease_node = None
        self._lease_executor = None
        self._lease_thread = None

        if self.lease_mode == 'dedicated':
            self.lease_node = Node(LEASE_NODE_NAME)
            host, group = self.lease_node, None
        elif self.lease_mode == 'mutex':
            host, group = self, MutuallyExclusiveCallbackGroup()
        else:
            # Action 대기와 lease 확인을 분리합니다. 실제 직렬 기록은 원장·권한 잠금이 담당합니다.
            host, group = self, ReentrantCallbackGroup()

        self.lease_service = host.create_service(
            CheckCommandLease, lease_service_name(self.robot_id), self.on_check,
            qos_profile=LEASE_SERVICE_QOS, callback_group=group)

        if policy == 'operational':
            # C4 토픽과 CheckCommandLease가 같은 RuntimeAuthority·SQLite를 공유한다.
            self.lease_topics = LeaseTopics(self, authority, self.ledger, group)
            # D4 소스는 수정하지 않고 공통 계약의 요청·응답 Topic으로만 연결합니다.
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            event_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
            # 배정 확인 토픽은 계약 EVENT의 depth 50입니다. 서비스 큐 크기와 별개입니다.
            prefix = f'/ax/{self.robot_id}/executor/assignment_check'
            self.assignment_requests = self.create_publisher(
                AssignmentCheckRequest, prefix + '/request', event_qos)
            self.assignment_responses = self.create_subscription(
                AssignmentCheckResponse, prefix + '/response',
                self.authority.confirm_assignment, event_qos, callback_group=group)
            self.assignment_monitor = AssignmentMonitor(
                self.authority, self.request_assignment_check)
            self.assignment_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.assignment_timer = self.create_timer(
                # 첫 확인뿐 아니라 이후 모든 주기 확인에도 예외 보호를 적용합니다.
                0.1, lambda: self.assignment_monitor.timer_tick(self.get_logger().error),
                clock=self.assignment_clock,
                callback_group=MutuallyExclusiveCallbackGroup())

        others = self.duplicate_servers(self.get_parameter('name_check_s').value)

        if others:
            self.destroy_node()
            raise RuntimeError('같은 로봇의 실행기·lease 서버가 이미 실행 중입니다: ' + ', '.join(others))

        self.get_logger().warning(
            f'로컬 작업 실행기(lease 정책 {authority.policy}, lease {self.lease_mode}, '
            f'스레드 {self.thread_count()}). '
            f'lease 원장: {path}. operational은 확인된 배정·활성 Goal·lease가 없으면 거절합니다. '
            'dev_allow/dev_deny는 개발 시험 전용입니다.')
        # 모의 계산과 다른 원장·dispatcher를 사용한다. 기본값으로 실제 후퇴를 열지 않는다.
        self.operational = OperationalRetract(self)
        # A3 내부 PICK/PLACE 요청은 기존 C4 ManipulateObject Action으로 전달합니다.
        self.manipulation = ManipulationDispatcher(self)
        self.server.register_handle_accepted_callback(self.on_goal_accepted)

    def uses_operational_dispatch(self, request):
        operational = getattr(self, 'operational', None)
        if request.task_kind == ExecuteLocalTask.Goal.CONFIRM_LOAD:
            return bool(operational and operational.handoff_enabled)
        return request.task_kind in OPERATIONAL_KINDS

    def accept_goal(self, request):
        """실제 작업과 모의 작업의 실행 ID가 충돌하지 않게 합니다."""
        operational = getattr(self, 'operational', None)
        if self.uses_operational_dispatch(request):
            return operational.accept(request) if operational else GoalResponse.REJECT
        if request.task_kind in self.manipulation.TASK_OPERATIONS:
            return self.manipulation.accept(request)
        if operational:
            try:
                if operational.store.lookup(request.execution.execution_id) is not None:
                    return GoalResponse.REJECT
            except sqlite3.Error as error:
                operational.failed = True
                if isinstance(self.authority, RuntimeAuthority):
                    self.authority.invalidate_assignment()
                self.get_logger().error(f'Operational ledger unavailable: {error!r}')
                return GoalResponse.REJECT
        return super().accept_goal(request)

    def on_goal_accepted(self, handle):
        """처리 스레드가 시작하기 전에 실제 작업의 원래 Goal UUID를 선점합니다."""
        if self.uses_operational_dispatch(handle.request):
            self.operational.admitted(handle)
        elif handle.request.task_kind in self.manipulation.TASK_OPERATIONS:
            self.manipulation.admitted(handle)
        handle.execute()

    async def execute_action(self, handle):
        """실제 작업만 운영 실행기로 분기하며 모의 결과 계산을 실제 복구에 재사용하지 않습니다."""
        if self.uses_operational_dispatch(handle.request):
            return await self.operational.execute(handle)
        if handle.request.task_kind in self.manipulation.TASK_OPERATIONS:
            return await self.manipulation.execute(handle)
        return await super().execute_action(handle)

    def cancel_goal(self, handle):
        """실제 후퇴의 취소는 명령 차단·A4 취소·실제 정지 확인으로 이어집니다."""
        if self.uses_operational_dispatch(handle.request):
            return self.operational.cancel(handle)
        if handle.request.task_kind in self.manipulation.TASK_OPERATIONS:
            return self.manipulation.cancel(handle)
        return super().cancel_goal(handle)

    def update_task_status(self, phase, execution=None, result=None):
        """실제 작업 뒤 모의 작업을 시작해도 실제 출처·valid 표시를 물려받지 않습니다."""
        with self._status_lock:
            if self.task_status.meta.source_id == f'a3_local_task_executor_{self.robot_id}':
                self.task_status = make_unassigned_mock_idle(self.robot_id, uuid4().hex)
        return super().update_task_status(phase, execution, result)

    def publish_task_status(self):
        """실제 상태도 시계·원장 장애 시 유효한 정상 상태처럼 발행하지 않습니다."""
        operational = getattr(self, 'operational', None)
        if operational is not None:
            with self._status_lock:
                meta = self.task_status.meta
                if meta.source_id == operational.source:
                    clock_ok = self.get_clock().now().nanoseconds > 0
                    meta.valid = clock_ok and not operational.failed
                    meta.validity_reason = (
                        '' if meta.valid else
                        'A3_RECORD_FAILED' if operational.failed else 'CLOCK_INVALID')
        try:
            return super().publish_task_status()
        except Exception as error:
            if operational is None:
                raise
            operational.failed = True
            if isinstance(self.authority, RuntimeAuthority):
                self.authority.invalidate_assignment()
            self.get_logger().error(f'Task status publish failed: {error!r}')

    def request_assignment_check(self, execution):
        """상위 배정 확인 요청을 기록한 뒤 계약 토픽으로 보냅니다."""
        # 요청 발행 자체는 승인이 아니다. 실제 D4 응답의 세션·세대·기한 검사를 통과해야 권한이 생긴다.
        import uuid

        if not isinstance(self.authority, RuntimeAuthority):
            raise RuntimeError('assignment checks require operational policy')
        request = AssignmentCheckRequest()
        request.request_id = uuid.uuid4().hex
        request.a_session_id = self.authority.session_id
        request.robot_id = self.robot_id
        request.assignment_id = execution.assignment_id
        request.assignment_generation = execution.assignment_generation
        self.authority.begin_assignment_check(
            request.request_id, request.assignment_id, request.assignment_generation)
        # 응답을 기다릴 요청만 등록한다. 상대 D4가 준비되지 않았다고 여기서 허용 응답을 만들지 않는다.
        self.assignment_requests.publish(request)
        return request.request_id

    def start_task_authority(self, execution):
        """실제 작업의 배정 확인과 권한 추적을 시작합니다."""
        # 실제 dispatcher의 시작 입구입니다. 함수가 있다고 현재 모의 Action과 연결된 것은 아닙니다.
        # 실제 연결 시험에서는 접수·영속화한 실행을 넣는다. 시험용 배정/Goal을 운영 승인 근거로 쓰지 않는다.
        if not isinstance(self.authority, RuntimeAuthority):
            raise RuntimeError('task authority requires operational policy')
        self.assignment_monitor.start(execution)

    def register_manipulation_goal(self, execution, goal_id, budgets):
        """내 dispatcher가 보낼 Goal을 등록합니다. C4 요청 자체로 배정·Goal을 만들지 않습니다."""
        if not isinstance(self.authority, RuntimeAuthority):
            raise RuntimeError('manipulation leases require operational policy')
        self.authority.activate_goal(execution, goal_id)
        try:
            self.lease_topics.protocol.register_budgets(execution.execution_id, goal_id, budgets)
        except Exception:
            self.authority.finish_goal(execution.execution_id, goal_id)
            raise

    def revoke_manipulation_lease(self, reason='LEASE_REVOKED'):
        """현재 C4 lease를 차단하고 revoke·부모 Goal cancel을 함께 요청합니다."""
        self.lease_topics.revoke_current(reason)

    def finish_manipulation_goal(self, execution_id, goal_id):
        """하위 Action 종료를 받은 dispatcher가 호출해 늦은 이전 Goal 요청을 차단합니다."""
        return self.lease_topics.finish_goal(execution_id, goal_id)

    def stop_task_authority(self, execution_id):
        """현재 실제 작업의 배정 확인 추적을 종료합니다."""
        # 배정 재확인 중단과 권한 해제만 담당합니다. 물리 취소·정지 확인을 대신하지 않습니다.
        if not isinstance(self.authority, RuntimeAuthority):
            raise RuntimeError('task authority requires operational policy')
        if (self.authority.context is not None
                and self.authority.context.execution_id == execution_id):
            self.revoke_manipulation_lease()
        return self.assignment_monitor.stop(execution_id)

    # 실행기 스레드 수
    def thread_count(self):
        # 역할: 실행기 모드에 필요한 스레드 수를 반환합니다.
        return int(self.get_parameter('threads').value)

    # lease 전용 노드를 전용 단일 스레드 실행기로 돌린다(dedicated 모드에서만)
    def start_lease_thread(self):
        # 역할: 분리 모드에서 명령 확인 전용 실행기 스레드를 시작합니다.
        if self.lease_node is None or self._lease_thread is not None:
            return

        self._lease_executor = SingleThreadedExecutor()
        self._lease_executor.add_node(self.lease_node)
        self._lease_thread = threading.Thread(
            target=self._lease_executor.spin, name='lease_check', daemon=True)
        self._lease_thread.start()

    # lease 전용 실행기 스레드를 멈춘다
    def stop_lease_thread(self):
        # 역할: 명령 확인 전용 실행기를 멈추고 스레드를 정리합니다.
        if self._lease_executor is None:
            return

        self._lease_executor.shutdown()
        self._lease_thread.join(timeout=5)
        self._lease_executor = None
        self._lease_thread = None

    # 자기(와 lease 전용 노드) 말고 같은 lease 서비스나 Action 서비스를 내는 노드를 wait_s 동안 찾는다
    def duplicate_servers(self, wait_s):
        # 역할: 같은 로봇의 실행 서버가 중복되어 있는지 탐색합니다.
        names = {lease_service_name(self.robot_id),
                 execute_action_name(self.robot_id) + '/_action/send_goal'}
        mine = {(self.get_name(), self.get_namespace()), (LEASE_NODE_NAME, '/')}
        deadline = time.monotonic() + float(wait_s)
        found = set()

        while True:
            for name, namespace in self.get_node_names_and_namespaces():
                if (name, namespace) in mine:
                    continue

                try:
                    services = self.get_service_names_and_types_by_node(name, namespace)
                except Exception:  # noqa: B902 - 사라진 노드는 건너뛴다
                    continue

                for service, _ in services:
                    if service in names:
                        found.add(f'{namespace.rstrip("/")}/{name}:{service}')

            if found or time.monotonic() >= deadline:
                return sorted(found)

            time.sleep(0.1)

    # lease 요청을 판정기에 넘기고 응답을 채운다(lease 콜백 그룹, 직렬)
    def on_check(self, request, reply):
        # 승연님 A4·양현승님 A2의 명령 확인에 답합니다. 요청자가 자기 권한을 등록하지 못하게 합니다.
        # 역할: 명령 확인 요청을 판정하고 서비스 응답 필드를 채웁니다.
        return fill_lease_reply(self.checker, request, reply)

    def on_arm_joint_state(self, message):
        """하위 Action 결과 대신 실제 관절 피드백을 후퇴 판정기에 전달한다."""
        self.arm_retraction.update(
            message, self.get_clock().now().nanoseconds * 1e-9, time.monotonic())

    def arm_retraction_evidence(self):
        """내부 관측만 반환하며 작업 성공·잠금 해제·주행 허가를 자동 생성하지 않는다."""
        return self.arm_retraction.snapshot(
            self.get_clock().now().nanoseconds * 1e-9, time.monotonic())

    # lease 원장을 닫고 모의 실행기 정리를 이어 한다
    def destroy_node(self):
        # 역할: 노드가 소유한 원장을 닫고 상위 노드를 정리합니다.
        if hasattr(self, 'operational'):
            self.operational.close()
        if hasattr(self, 'lease_topics'):
            self.lease_topics.close()
        if isinstance(getattr(self, 'authority', None), RuntimeAuthority):
            self.authority.invalidate_assignment()
        if hasattr(self, 'assignment_timer'):
            self.assignment_timer.cancel()
        self.stop_lease_thread()
        if isinstance(getattr(self, 'authority', None), RuntimeAuthority):
            self.authority.close()

        if getattr(self, 'lease_node', None) is not None:
            self.lease_node.destroy_node()
            self.lease_node = None

        if getattr(self, 'ledger', None) is not None:
            self.ledger.close()
            self.ledger = None

        return super().destroy_node()


def main(args=None):
    # 역할: 실행 인자를 받아 노드를 시작하고 종료 시 자원을 정리합니다.
    rclpy.init(args=args)
    node = LocalTaskExecutor()
    executor = MultiThreadedExecutor(num_threads=node.thread_count())
    executor.add_node(node)
    node.start_lease_thread()

    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
