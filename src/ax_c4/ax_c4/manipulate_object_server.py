"""C4 ManipulateObject ROS2 Action 서버.

운영 모드에서는 A3 lease, A4 ProtectedArmTrajectory, A2 ToolCommand의
기존 계약을 그대로 호출한다. 공통 계약에 없는 궤적 생성·물체 인식·차체
이동은 이 노드가 임의로 만들지 않는다. 해당 입력이 아직 연결되지 않은
개발 환경에서는 ``mock_execution:=true``로 모의 응답을 주입할 수 있다.
"""

from collections import deque
from dataclasses import dataclass, replace
import math
import threading
import time
import uuid

from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ax_interfaces.action import ManipulateObject, ProtectedArmTrajectory
from ax_interfaces.msg import (
    AttachState,
    CandidateSetList,
    ExecutionLeaseGrant,
    ExecutionLeaseRequest,
    ExecutionLeaseRevoke,
    GroupTaskList,
    ToolHoldState,
)
from ax_interfaces.srv import ToolCommand

from .c4_state_machine import (
    Budget,
    C4StateMachine,
    ExecutionResult,
    GoalSnapshot,
    HoldStateSnapshot,
    HoldStateTracker,
    LeaseGrant,
    PeerTaskSnapshot,
    Phase,
    Validation,
)
from .trajectory_catalog import TrajectoryCatalog


def _boot_now() -> float:
    """계약의 수신 TTL·lease·예산 감시에 사용하는 CLOCK_BOOTTIME."""

    return time.clock_gettime(time.CLOCK_BOOTTIME)


@dataclass(frozen=True)
class _AttachCache:
    """A2 원시 AttachState의 최신 안전 검증 캐시."""

    message: AttachState | None = None
    received_at: float = 0.0


@dataclass
class _FleetTaskCache:
    """D2 작업 목록과 수신 시각. 무효 목록은 보관하지 않는다."""

    message: GroupTaskList | None = None
    received_at: float = 0.0
    source_session_id: str = ""
    revision: int = 0


class ManipulateObjectServer(Node):
    """한 로봇의 조작 Goal을 순차적으로 보호 실행하는 C4 노드."""

    def __init__(self):
        super().__init__("c4_manipulate_object_server")
        p = self.declare_parameter
        self.robot_id = str(p("robot_id", "robot_1").value)
        self.mock_execution = bool(p("mock_execution", False).value)
        self.execute_post_contact = bool(p("execute_post_contact", False).value)
        if self.execute_post_contact and self.mock_execution:
            raise ValueError("Post-contact trajectory execution requires the protected arm")
        self.trajectory_catalog = TrajectoryCatalog(
            p("verified_trajectories_file", "").value,
            reload=p("reload_verified_trajectories", False).value)
        self.base_tf = Buffer(node=self) if self.execute_post_contact else None
        self.base_tf_listener = TransformListener(self.base_tf, self) if self.base_tf is not None else None
        self.joints = deque(maxlen=32)
        self._joints_lock = threading.Lock()
        self.feedback_period_s = float(p("feedback_period_s", 0.1).value)
        self.state_ttl_s = float(p("state_ttl_s", 0.3).value)
        self.hold_publish_period_s = 0.1
        self.hold_state_ttl_s = 0.5
        self.arm_joint_names = list(p("mock_arm_joint_names", ["joint_1"]).value)
        self.mock_arm_positions = list(p("mock_arm_positions", [0.0]).value)
        self.session_id = uuid.uuid4().hex
        self.machine = C4StateMachine(self.robot_id)
        self.attach = _AttachCache()
        self._attach_lock = threading.Lock()
        self._attach_history = deque(maxlen=16)
        self._retired_attach_sessions = set()
        self.fleet_tasks = _FleetTaskCache()
        self.candidate_snapshot = None
        self._candidate_lock = threading.Lock()
        self.hold_states = HoldStateTracker(
            ttl_s=self.hold_state_ttl_s, session_id=self.session_id)
        self._hold_attach_proof = None
        self._hold_lock = threading.RLock()
        self._fleet_tasks_lock = threading.RLock()
        self.grants: dict[str, ExecutionLeaseGrant] = {}
        self.revoked: dict[str, str] = {}
        self.active_goal = None
        self.active_arm_goal = None
        self.attempt_started_ros_time = None
        self._callback_group = ReentrantCallbackGroup()

        base = f"/ax/{self.robot_id}"
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        event_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # C4 → A3: lease 요청, A3 → C4: grant/revoke.
        self.lease_request_pub = self.create_publisher(
            ExecutionLeaseRequest, f"{base}/manipulation/lease/request", event_qos)
        self.create_subscription(
            ExecutionLeaseGrant, f"{base}/manipulation/lease/grant",
            self._on_lease_grant, event_qos, callback_group=self._callback_group)
        self.create_subscription(
            ExecutionLeaseRevoke, f"{base}/manipulation/lease/revoke",
            self._on_lease_revoke, event_qos, callback_group=self._callback_group)

        # C4 → A2: 공구 요청, A2 → C4: 원시 부착 상태.
        self.tool_client = self.create_client(
            ToolCommand, f"{base}/manipulation/tool_command",
            callback_group=self._callback_group)
        self.create_subscription(
            AttachState, f"{base}/manipulation/attach_state",
            self._on_attach, state_qos, callback_group=self._callback_group)
        # 계약 운영 토픽을 사용한다. 개발 D2의 /ax/dev 토픽은 운영 토픽과
        # 분리되어 있으므로, 직접 remap하지 않고 별도 relay 또는 계약 메시지
        # 주입 하네스를 통해 이 구독에 연결한다.
        self.create_subscription(
            GroupTaskList, "/ax/fleet/tasks", self._on_fleet_tasks,
            state_qos, callback_group=self._callback_group)
        self.create_subscription(
            CandidateSetList, f"{base}/manipulation/candidates", self._on_candidates,
            state_qos, callback_group=self._callback_group)

        # C4 → D2: 공구 보유 판정. 수락 응답만으로 HELD를 발행하지 않는다.
        self.hold_pub = self.create_publisher(
            ToolHoldState, f"{base}/manipulation/hold_state", state_qos)
        self.hold_timer = self.create_timer(
            self.hold_publish_period_s, self._republish_hold,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
            callback_group=self._callback_group)

        # C4 → A4: 실제 팔 제어기는 A4만 호출한다.
        self.arm_client = self.create_action_client(
            ProtectedArmTrajectory, f"{base}/arm/execute_trajectory")
        self.create_subscription(JointState, f"{base}/joint_states", self._on_joints,
                                 rclpy.qos.qos_profile_sensor_data,
                                 callback_group=self._callback_group)

        self.server = ActionServer(
            self,
            ManipulateObject,
            f"{base}/manipulation/execute",
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._callback_group,
        )
        self.get_logger().info(
            f"C4 ready for {self.robot_id}; mock_execution={self.mock_execution}")

    def create_action_client(self, action_type, name):
        """ActionClient 생성을 작은 함수로 감싸 테스트 대체 지점을 만든다."""

        from rclpy.action import ActionClient
        return ActionClient(self, action_type, name, callback_group=self._callback_group)

    def _on_candidates(self, snapshot):
        meta = snapshot.meta
        if (snapshot.robot_id != self.robot_id or meta.source_id != "c3_candidate_publisher"
                or meta.schema_version != 1 or not meta.source_session_id or meta.revision <= 0):
            return
        with self._candidate_lock:
            previous = self.candidate_snapshot
            if (previous is not None and previous[0].meta.source_session_id == meta.source_session_id
                    and previous[0].meta.revision > meta.revision):
                return
            self.candidate_snapshot = snapshot, _boot_now()

    def _candidate_hint_matches(self, request):
        hint = request.candidate_preference
        if not hint.proposal_id or not hint.candidate_id or not hint.candidate_set_id:
            return False
        with self._candidate_lock:
            current = self.candidate_snapshot
        if current is None or _boot_now() - current[1] >= 1.0:
            return False
        snapshot = current[0]
        if not snapshot.meta.valid:
            return False
        target = request.target_pose
        now = self.get_clock().now().nanoseconds
        for group in snapshot.candidate_sets:
            meta = group.meta
            stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
            if (group.robot_id != self.robot_id or group.object_id != request.object_id
                    or group.candidate_set_id != hint.candidate_set_id or group.scene_revision != hint.scene_revision
                    or not meta.valid or meta.source_session_id != snapshot.meta.source_session_id
                    or stamp <= 0 or not 0 <= now - stamp < 1_000_000_000):
                continue
            for item in group.candidates:
                if (item.candidate_id != hint.candidate_id or not item.reachable or not item.collision_free
                        or item.tool_target.header.frame_id != target.header.frame_id):
                    continue
                p, q = item.tool_target.pose.position, item.tool_target.pose.orientation
                tp, tq = target.pose.position, target.pose.orientation
                rotation = tq.x, tq.y, tq.z, tq.w
                if (math.dist((p.x, p.y, p.z), (tp.x, tp.y, tp.z)) <= 1e-6
                        and min(math.dist((q.x, q.y, q.z, q.w), rotation),
                                math.dist((-q.x, -q.y, -q.z, -q.w), rotation)) <= 1e-6):
                    return True
        return False

    @staticmethod
    def _goal_id(goal_handle) -> str:
        """ROS Action UUID를 계약의 소문자 32자리 goal_id로 변환한다."""

        return bytes(goal_handle.goal_id.uuid).hex()

    def _snapshot(self, goal_handle) -> GoalSnapshot:
        """ROS Goal을 상태 머신이 이해하는 불변 값으로 복사한다."""

        goal = goal_handle.request
        position = goal.target_pose.pose.position
        orientation = goal.target_pose.pose.orientation
        target_values = (
            position.x, position.y, position.z,
            orientation.x, orientation.y, orientation.z, orientation.w,
        )
        budgets = tuple(
            Budget(
                budget_grant_id=b.budget_grant_id,
                kind=b.kind,
                granted_attempts=int(b.granted_attempts),
                allowed_execution_ids=tuple(b.allowed_execution_ids),
                time_budget_s=float(b.time_budget_s),
            )
            for b in goal.budgets
        )
        return GoalSnapshot(
            goal_id=self._goal_id(goal_handle),
            robot_id=self.robot_id,
            execution_id=goal.execution.execution_id,
            execution_operation=str(goal.execution.operation),
            assignment_id=goal.execution.assignment_id,
            task_revision=int(goal.execution.task_revision),
            root_execution_id=goal.execution.root_execution_id,
            step_key=goal.execution.step_key,
            derive_rule_version=goal.execution.derive_rule_version,
            attempt_index=int(goal.execution.attempt_index),
            task_id=goal.execution.task_id,
            assignment_generation=int(goal.execution.assignment_generation),
            transfer_id=goal.execution.transfer_id,
            object_id=goal.object_id,
            operation=int(goal.operation),
            peer_robot_id=goal.peer_robot_id,
            target_frame=goal.target_pose.header.frame_id,
            target_values_finite=all(math.isfinite(value) for value in target_values),
            target_stamp_valid=(
                goal.target_pose.header.stamp.sec > 0
                or goal.target_pose.header.stamp.nanosec > 0
            ),
            peer_verified=not goal.peer_robot_id,
            budgets=budgets,
            has_candidate_preference=bool(goal.has_candidate_preference),
            target_pose_values=target_values,
        )

    def _on_goal(self, goal_request):
        """Goal 접수 시에는 형식과 중복만 확인하고 물리 동작은 시작하지 않는다."""

        # 실제 Goal UUID는 on_goal 시점의 handle에 없으므로, 상세 검증은
        # execute callback에서 다시 수행한다. 여기서는 operation만 빠르게 거절한다.
        if goal_request.operation not in (ManipulateObject.Goal.PICK,
                                          ManipulateObject.Goal.PLACE):
            return GoalResponse.REJECT
        # Jazzy rclpy는 ACCEPT_AND_EXECUTE가 아니라 ACCEPT를 사용한다.
        # ActionServer의 기본 실행 경로는 execute_callback으로 이어진다.
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        """취소는 무조건 새 하위 명령을 만들지 않는 방향으로 수락한다."""

        execution_id = goal_handle.request.execution.execution_id
        self.machine.request_cancel(execution_id)
        return CancelResponse.ACCEPT

    def _on_lease_grant(self, message):
        """A3 grant를 request_id별로 저장한다. 다른 Goal의 grant는 실행 중 무시된다."""

        self.grants[message.request_id] = message

    def _on_lease_revoke(self, message):
        """현재 Goal과 일치하는 lease 철회만 기록한다."""

        reason = message.reason_code or "LEASE_REVOKED"
        self.revoked[message.execution_id] = reason
        self.machine.revoke(
            message.execution_id,
            message.goal_id,
            int(message.lease_generation),
            reason,
        )

    def _on_attach(self, message):
        """A2의 원시 부착 신호를 저장한다. 이 신호만으로 성공을 확정하지 않는다."""

        meta = message.meta
        if (message.robot_id != self.robot_id or meta.schema_version != 1
                or not meta.source_id or not meta.source_session_id or not meta.revision):
            return
        identity = (meta.source_id, meta.source_session_id)
        with self._attach_lock:
            if identity in self._retired_attach_sessions:
                return
            if self.attach.message is not None:
                previous = self.attach.message.meta
                previous_identity = (previous.source_id, previous.source_session_id)
                if identity != previous_identity:
                    self._retired_attach_sessions.add(previous_identity)
                    self._attach_history.clear()
                else:
                    stamp = (meta.header.stamp.sec, meta.header.stamp.nanosec)
                    old_stamp = (previous.header.stamp.sec, previous.header.stamp.nanosec)
                    if (meta.revision < previous.revision or stamp < old_stamp
                            or (stamp == old_stamp and meta.revision == previous.revision)):
                        return
            self.attach = _AttachCache(message=message, received_at=_boot_now())
            self._attach_history.append(self.attach)

    def _on_fleet_tasks(self, message):
        """D2 작업 목록을 세션·revision 순서대로 보관한다."""

        meta = message.meta
        session_id = meta.source_session_id
        revision = int(meta.revision)
        with self._fleet_tasks_lock:
            if not meta.valid or not session_id or revision <= 0:
                self.fleet_tasks = _FleetTaskCache(received_at=_boot_now())
                return
            if (session_id == self.fleet_tasks.source_session_id
                    and revision < self.fleet_tasks.revision):
                return
            self.fleet_tasks = _FleetTaskCache(
                message=message,
                received_at=_boot_now(),
                source_session_id=session_id,
                revision=revision,
            )

    def _peer_task_snapshot(self, goal: GoalSnapshot) -> PeerTaskSnapshot | None:
        """Goal 식별자와 일치하는 신선한 D2 작업의 상대 배정을 추출한다."""

        if not goal.peer_robot_id:
            return None
        with self._fleet_tasks_lock:
            cache = self.fleet_tasks
            message = cache.message
            if message is None or _boot_now() - cache.received_at > 3.0:
                return None
            meta = message.meta
            stamp_s = meta.header.stamp.sec + meta.header.stamp.nanosec / 1e9
            now_s = self.get_clock().now().nanoseconds / 1e9
            if (not meta.valid or not meta.source_session_id
                    or int(meta.revision) <= 0 or stamp_s <= 0
                    or now_s <= 0 or now_s < stamp_s
                    or now_s - stamp_s > 3.0):
                return None
            task = next(
                (item for item in message.tasks
                 if item.task_id == goal.task_id), None)
            if task is None:
                return None
            if (not task.transfer_id or task.assignment_generation <= 0
                    or not task.manipulator_robot_id
                    or not task.transporter_robot_id):
                return None
            return PeerTaskSnapshot(
                task_id=task.task_id,
                transfer_id=task.transfer_id,
                assignment_generation=int(task.assignment_generation),
                manipulator_robot_id=task.manipulator_robot_id,
                transporter_robot_id=task.transporter_robot_id,
            )

    def _verify_peer_task(self, goal: GoalSnapshot) -> Validation:
        """상대 작업 검증 실패 시 어떤 물리 단계도 시작하지 않는다."""

        return self.machine.validate_peer_task(goal, self._peer_task_snapshot(goal))

    def _attempt_usage_messages(self, execution):
        """상태 머신의 시도 기록을 Action의 AttemptUsage 배열로 변환한다."""

        from ax_interfaces.msg import AttemptUsage

        usage = []
        for attempt in execution.attempts:
            record = AttemptUsage()
            record.budget_grant_id = attempt.budget_grant_id
            record.execution_id = attempt.execution_id
            record.attempt_index = attempt.attempt_index
            record.kind = attempt.kind
            record.state = {
                "STARTED": AttemptUsage.STARTED,
                "FINISHED": AttemptUsage.FINISHED,
                "UNCERTAIN": AttemptUsage.UNCERTAIN,
            }.get(attempt.state, AttemptUsage.UNSPECIFIED)
            if attempt.started_at_ros_s > 0:
                record.started_at.sec = int(attempt.started_at_ros_s)
                record.started_at.nanosec = int(
                    (attempt.started_at_ros_s - record.started_at.sec) * 1e9)
            if attempt.started_at_ros_s > 0:
                record.started_at.sec = int(attempt.started_at_ros_s)
                record.started_at.nanosec = int(
                    (attempt.started_at_ros_s - record.started_at.sec) * 1e9)
            record.elapsed_s = float(attempt.elapsed_s)
            usage.append(record)
        return usage

    def _publish_feedback(self, goal_handle, phase: Phase, progress: float, execution):
        """현재 단계·진행률·예산 사용 기록을 Action Feedback으로 발행한다."""

        feedback = ManipulateObject.Feedback()
        feedback.phase = phase.value
        feedback.progress = float(max(0.0, min(1.0, progress)))
        feedback.usage = self._attempt_usage_messages(execution)
        goal_handle.publish_feedback(feedback)

    def _publish_hold(
        self, goal: GoalSnapshot, state: int, evidence: str,
        *, evidence_valid: bool = True, sample: _AttachCache | None = None,
    ):
        """새 보유 판정을 기록하고 즉시 발행한다."""

        with self._hold_lock:
            snapshot = self.hold_states.update(
                goal.object_id, state, evidence, _boot_now(),
                evidence_valid=evidence_valid)
            self._hold_attach_proof = self._attach_proof(sample) if snapshot.valid else None
            self._publish_hold_snapshot(snapshot)

    def _republish_hold(self):
        """같은 A2 세션의 새 근거가 들어올 때만 보유 상태를 연장한다."""

        with self._hold_lock:
            now = _boot_now()
            snapshot = self.hold_states.current(now)
            if snapshot is not None and snapshot.valid and self._hold_attach_proof is not None:
                sample = self._attach_for_current_clock()
                proof = self._attach_proof(sample)
                if proof is not None and proof != self._hold_attach_proof:
                    valid, reason = self._verify_attach(
                        snapshot.object_id, snapshot.state == C4StateMachine.HELD, sample)
                    same_source = proof[:2] == self._hold_attach_proof[:2]
                    if valid and same_source and proof[2:4] > self._hold_attach_proof[2:4]:
                        snapshot = self.hold_states.update(
                            snapshot.object_id, snapshot.state, reason, now)
                        self._hold_attach_proof = proof
                    elif not same_source or (not valid and reason != "ATTACH_STATE_STALE"):
                        snapshot = self.hold_states.update(
                            snapshot.object_id, C4StateMachine.UNKNOWN_HOLD,
                            reason if not valid else "ATTACH_STATE_INVALID", now)
                        self._hold_attach_proof = None
            if snapshot is not None:
                self._publish_hold_snapshot(snapshot)

    def _publish_hold_snapshot(self, snapshot: HoldStateSnapshot):
        """snapshot을 ROS 메시지로 변환한다. 재발행은 revision을 바꾸지 않는다."""

        message = ToolHoldState()
        message.robot_id = self.robot_id
        message.object_id = snapshot.object_id
        message.state = snapshot.state
        message.evidence = snapshot.evidence
        message.meta.valid = snapshot.valid
        message.meta.validity_reason = "" if snapshot.valid else snapshot.evidence
        message.meta.schema_version = 1
        message.meta.source_id = "c4_manipulate_object_server"
        message.meta.source_session_id = self.session_id
        message.meta.revision = snapshot.revision
        message.meta.header.stamp = self.get_clock().now().to_msg()
        self.hold_pub.publish(message)

    def _request_lease(self, goal: GoalSnapshot, execution, kind=None) -> LeaseGrant | None:
        """A3에 FIRST lease를 요청하고 같은 request_id의 grant만 기다린다."""

        if kind is None:
            kind = ExecutionLeaseRequest.FIRST
        for _ in range(self.machine.max_resync_attempts + 1):
            request_id = uuid.uuid4().hex
            if self.mock_execution:
                generation = (
                    execution.lease.lease_generation
                    if kind == ExecutionLeaseRequest.RENEW else 1
                )
                return LeaseGrant(request_id, goal.goal_id, goal.execution_id,
                                  generation, True, 1.5)

            request = ExecutionLeaseRequest()
            request.kind = kind
            request.goal_id = goal.goal_id
            request.c_session_id = self.session_id
            request.request_id = request_id
            request.execution_id = goal.execution_id
            request.budget_grant_id = next(
                b.budget_grant_id for b in goal.budgets if b.kind == "GRASP_ATTEMPT")
            request.lease_generation = (
                execution.lease.lease_generation
                if kind == ExecutionLeaseRequest.RENEW else 0
            )
            sent_at = _boot_now()
            self.lease_request_pub.publish(request)
            deadline = sent_at + 1.0
            while _boot_now() < deadline and rclpy.ok():
                message = self.grants.pop(request_id, None)
                if message is not None:
                    return LeaseGrant(
                        message.request_id,
                        message.goal_id,
                        message.execution_id,
                        int(message.lease_generation),
                        bool(message.granted),
                        float(message.lease_s),
                        message.reason_code,
                        requested_at_s=sent_at,
                    )
                time.sleep(0.01)
            execution.resync_attempts += 1
        return None

    def _ensure_runtime(self, goal: GoalSnapshot, execution):
        """물리 명령 직전에 lease와 실행 시간 예산을 다시 확인한다."""

        now = _boot_now()
        check = self.machine.check_runtime(goal.execution_id, now)
        if not check.ok:
            return check

        remaining = execution.lease.lease_s - (now - execution.lease_started_at)
        if remaining <= 0.5:
            grant = self._request_lease(goal, execution, ExecutionLeaseRequest.RENEW)
            if grant is None:
                return Validation(
                    False,
                    "LEASE_RESYNC_UNCERTAIN",
                    "A3 lease renewal response was not received",
                )
            renewed = self.machine.renew_lease(
                goal.execution_id, grant, _boot_now())
            if not renewed.ok:
                return renewed
        return self.machine.check_runtime(goal.execution_id, _boot_now())

    def _wait_future(self, future, timeout_s: float, goal_handle=None):
        """ROS Future를 제한 시간 안에서 기다린다. 무한 대기는 안전하지 않다."""

        deadline = _boot_now() + timeout_s
        while not future.done() and _boot_now() < deadline and rclpy.ok():
            if goal_handle is not None and goal_handle.is_cancel_requested:
                return None
            time.sleep(0.01)
        return future.result() if future.done() else None

    def _make_mock_trajectory(self) -> JointTrajectory:
        """연동 전 테스트용 궤적만 만든다.

        실제 운영 궤적은 C2/C3 관측·후보 및 로봇 모델 검증을 거쳐야 하므로
        공통 계약에 없는 IK나 충돌 회피를 이 함수에서 구현하지 않는다.
        """

        trajectory = JointTrajectory()
        trajectory.joint_names = self.arm_joint_names
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in self.mock_arm_positions]
        point.time_from_start.sec = 1
        trajectory.points = [point]
        return trajectory

    def _on_joints(self, message):
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        with self._joints_lock:
            if self.joints and stamp_ns < self.joints[-1][0]:
                self.joints.clear()
            if self.joints and stamp_ns == self.joints[-1][0]:
                return
            self.joints.append((stamp_ns, _boot_now(), message))

    def _arm_at_start(self, names, positions):
        now_ns = self.get_clock().now().nanoseconds
        with self._joints_lock:
            sample = next((sample for sample in reversed(self.joints) if sample[0] <= now_ns), None)
        if sample is None:
            return False
        stamp_ns, received, message = sample
        if (not 0 <= _boot_now() - received <= self.state_ttl_s
                or stamp_ns <= 0 or (now_ns - stamp_ns) / 1e9 > self.state_ttl_s
                or len(set(message.name)) != len(message.name)
                or len(message.position) != len(message.name)
                or len(message.velocity) != len(message.name)
                or not set(names) <= set(message.name)):
            return False
        return all(abs(message.position[message.name.index(name)] - expected) <= 0.02
                   and abs(message.velocity[message.name.index(name)]) <= 0.01
                   for name, expected in zip(names, positions))

    def _cancel_late_arm(self, future):
        try:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
        except Exception as error:
            self.get_logger().error(f"A4 late acceptance cancellation failed: {error!r}")

    def _base_at_anchor(self, robot_id, anchor):
        if self.base_tf is None or anchor is None:
            return False
        try:
            stamped = self.base_tf.lookup_transform("map", f"{robot_id}/base_link", Time())
        except TransformException:
            return False
        stamp = stamped.header.stamp.sec * 10**9 + stamped.header.stamp.nanosec
        now = self.get_clock().now().nanoseconds
        if stamp <= 0 or not 0 <= now - stamp <= int(self.state_ttl_s * 1e9):
            return False
        position, orientation = anchor
        p, q = stamped.transform.translation, stamped.transform.rotation
        current_rotation = (q.x, q.y, q.z, q.w)
        if not math.isclose(math.hypot(*current_rotation), 1., abs_tol=1e-5):
            return False
        rotation_error = min(math.dist(current_rotation, orientation),
                             math.dist(current_rotation, [-value for value in orientation]))
        return math.dist((p.x, p.y), position[:2]) <= .025 and rotation_error <= .015

    def _call_arm(self, goal: GoalSnapshot, goal_handle, execution, segment=None,
                  *, expected_attachment=None, anchors=()) -> tuple[bool, str]:
        """A4 ProtectedArmTrajectory를 호출한다."""

        if execution.cancel_requested:
            return False, "CANCELED"
        if execution.revoke_reason:
            return False, execution.revoke_reason
        runtime = self._ensure_runtime(goal, execution)
        if not runtime.ok:
            return False, runtime.reason_code
        if not self.mock_execution and not self.arm_client.wait_for_server(timeout_sec=1.0):
            return False, "A4_UNAVAILABLE"
        if self.mock_execution:
            trajectory = self._make_mock_trajectory()
        else:
            verified = segment if segment is not None else self.trajectory_catalog.resolve(goal_handle.request)
            if verified is None:
                return False, "TRAJECTORY_UNAVAILABLE"
            start, trajectory = verified
            start_deadline = _boot_now() + self.state_ttl_s
            while not self._arm_at_start(trajectory.joint_names, start):
                if goal_handle.is_cancel_requested:
                    return False, "CANCELED"
                if _boot_now() >= start_deadline or not rclpy.ok():
                    return False, "PRECONDITION_FAILED"
                time.sleep(.01)
        runtime = self._ensure_runtime(goal, execution)
        if not runtime.ok:
            return False, runtime.reason_code
        if goal_handle.is_cancel_requested:
            return False, "CANCELED"
        if not all(self._base_at_anchor(robot, anchor) for robot, anchor in anchors):
            return False, "PRECONDITION_FAILED"
        if expected_attachment is not None:
            trusted, reason = self._verify_attach(goal.object_id, expected_attachment)
            if not trusted:
                return False, reason
        arm_goal = ProtectedArmTrajectory.Goal()
        arm_goal.request_id = uuid.uuid4().hex
        arm_goal.authority = ProtectedArmTrajectory.Goal.AUTH_C_MANIPULATION
        arm_goal.execution_id = goal.execution_id
        arm_goal.goal_id = goal.goal_id
        arm_goal.lease_generation = execution.lease.lease_generation
        arm_goal.trajectory = trajectory
        if self.mock_execution:
            return True, ""
        future = self.arm_client.send_goal_async(arm_goal)
        handle = self._wait_future(future, 1.0, goal_handle)
        if handle is None:
            future.add_done_callback(self._cancel_late_arm)
            return False, "CANCEL_UNCERTAIN"
        if not handle.accepted:
            return False, "A4_REJECTED"
        self.active_arm_goal = handle
        result_future = handle.get_result_async()
        last_base_check = 0.
        try:
            while rclpy.ok() and not goal_handle.is_cancel_requested:
                runtime = self._ensure_runtime(goal, execution)
                if not runtime.ok:
                    self.get_logger().warning(
                        f"Canceling A4 goal {goal.execution_id}: {runtime.reason_code}")
                    self._wait_future(handle.cancel_goal_async(), 1.0)
                    return False, "CANCEL_UNCERTAIN"
                if expected_attachment is not None:
                    trusted, reason = self._verify_attach(goal.object_id, expected_attachment)
                    if not trusted:
                        self._wait_future(handle.cancel_goal_async(), 1.0)
                        return False, reason
                if anchors and _boot_now() - last_base_check >= .05:
                    last_base_check = _boot_now()
                    if not all(self._base_at_anchor(robot, anchor) for robot, anchor in anchors):
                        self._wait_future(handle.cancel_goal_async(), 1.0)
                        return False, "CANCEL_UNCERTAIN"
                if result_future.done():
                    break
                time.sleep(0.01)
            if goal_handle.is_cancel_requested or not result_future.done():
                self._wait_future(handle.cancel_goal_async(), 1.0)
                return False, "CANCEL_UNCERTAIN"
            result = result_future.result()
        finally:
            self.active_arm_goal = None
        if (result.status != GoalStatus.STATUS_SUCCEEDED
                or result.result.status.outcome != result.result.status.SUCCEEDED):
            return False, result.result.status.error_code or "A4_FAILED"
        return True, ""

    def _call_tool(self, goal: GoalSnapshot, command: int, goal_handle, execution) -> tuple[bool, str]:
        """A2 ToolCommand를 호출한다. accepted는 물리 완료가 아니다."""

        if goal_handle.is_cancel_requested or execution.cancel_requested:
            return False, "CANCELED"
        if execution.revoke_reason:
            return False, execution.revoke_reason
        runtime = self._ensure_runtime(goal, execution)
        if not runtime.ok:
            return False, runtime.reason_code
        if self.mock_execution:
            return True, ""
        if not self.tool_client.wait_for_service(timeout_sec=1.0):
            return False, "A2_UNAVAILABLE"
        runtime = self._ensure_runtime(goal, execution)
        if not runtime.ok:
            return False, runtime.reason_code
        if goal_handle.is_cancel_requested:
            return False, "CANCELED"
        request = ToolCommand.Request()
        request.request_id = uuid.uuid4().hex
        request.robot_id = self.robot_id
        request.execution_id = goal.execution_id
        request.goal_id = goal.goal_id
        request.object_id = goal.object_id
        request.lease_generation = execution.lease.lease_generation
        request.command = command
        response = self._wait_future(
            self.tool_client.call_async(request), 1.0, goal_handle)
        if goal_handle.is_cancel_requested:
            return False, "CANCEL_UNCERTAIN"
        if response is None or not response.accepted:
            return False, response.reason_code if response else "A2_TIMEOUT"
        return True, ""

    def _verify_attach(self, object_id: str, want_attached: bool,
                       cache: _AttachCache | None = None) -> tuple[bool, str]:
        """A2 AttachState와 최신성으로 PICK/PLACE의 물리 결과를 확인한다."""

        if self.mock_execution:
            return True, "MOCK_ATTACH_STATE"
        sample = self._attach_for_current_clock() if cache is None else cache
        if sample is None or _boot_now() - sample.received_at > self.state_ttl_s:
            return False, "ATTACH_STATE_STALE"
        message = sample.message
        stamp = message.meta.header.stamp.sec + message.meta.header.stamp.nanosec / 1e9
        now = self.get_clock().now().nanoseconds / 1e9
        check = C4StateMachine.validate_attach_evidence(
            robot_id=self.robot_id,
            object_id=object_id,
            message_robot_id=message.robot_id,
            message_object_id=message.object_id,
            attached=bool(message.attached),
            want_attached=want_attached,
            meta_valid=bool(message.meta.valid),
            revision=int(message.meta.revision),
            source_session_id=message.meta.source_session_id,
            stamp_s=stamp,
            now_s=now,
            ttl_s=self.state_ttl_s,
        )
        return check.ok, check.reason_code or "ATTACH_STATE_CONFIRMED"

    def _attach_cursor(self, cache: _AttachCache | None = None):
        message = (self.attach if cache is None else cache).message
        if message is None:
            return None
        return message.meta.source_id, message.meta.source_session_id, message.meta.revision

    def _attach_for_current_clock(self) -> _AttachCache | None:
        now_ns = self.get_clock().now().nanoseconds
        with self._attach_lock:
            if not self._attach_history:
                return None
            revision = self._attach_history[-1].message.meta.revision
            for sample in reversed(self._attach_history):
                meta = sample.message.meta
                if meta.revision != revision:
                    return None
                if meta.header.stamp.sec * 1_000_000_000 + meta.header.stamp.nanosec <= now_ns:
                    return sample
        return None

    @staticmethod
    def _attach_proof(cache: _AttachCache | None):
        if cache is None or cache.message is None:
            return None
        meta = cache.message.meta
        return (meta.source_id, meta.source_session_id, meta.header.stamp.sec,
                meta.header.stamp.nanosec, meta.revision)

    def _wait_attach_change(self, goal, goal_handle, execution, want_attached, cursor, since):
        if self.mock_execution:
            ok, reason = self._verify_attach(goal.object_id, want_attached)
            return ok, reason, None
        deadline = min(_boot_now() + 1.5, execution.budget_deadline_s)
        reason = "ATTACH_STATE_STALE"
        while _boot_now() < deadline and rclpy.ok():
            if (goal_handle.is_cancel_requested or execution.cancel_requested
                    or execution.revoke_reason):
                return False, "CANCEL_UNCERTAIN", None
            runtime = self._ensure_runtime(goal, execution)
            if not runtime.ok:
                return False, runtime.reason_code, None
            sample = self._attach_for_current_clock()
            current = self._attach_cursor(sample) if sample is not None else None
            advancing = (current is not None and (cursor is None or (
                current[:2] == cursor[:2] and current[2] > cursor[2])))
            if advancing and sample.received_at > since:
                ok, reason = self._verify_attach(goal.object_id, want_attached, sample)
                if ok:
                    return True, reason, sample
            time.sleep(0.02)
        return False, reason, None

    def _wait_tool_state(self, goal, goal_handle, execution, want_attached):
        deadline = _boot_now() + 1.0
        while True:
            valid, reason = self._verify_attach(goal.object_id, want_attached)
            if valid or reason != "ATTACH_STATE_STALE":
                return valid, reason
            if _boot_now() >= deadline:
                with self._attach_lock:
                    proof = self._attach_proof(self.attach)
                self.get_logger().debug(
                    f"AttachState confirmation timed out for {goal.execution_id}: "
                    f"last proof {proof!r}, ROS clock {self.get_clock().now().nanoseconds}")
                return False, reason
            if goal_handle.is_cancel_requested or not rclpy.ok():
                return False, "CANCEL_UNCERTAIN"
            runtime = self._ensure_runtime(goal, execution)
            if not runtime.ok:
                return False, runtime.reason_code
            time.sleep(.01)

    def _result_message(self, result: ExecutionResult):
        """내부 결과를 기존 Action Result 메시지로 변환한다."""

        message = ManipulateObject.Result()
        message.status.outcome = {
            "SUCCEEDED": message.status.SUCCEEDED,
            "FAILED": message.status.FAILED,
            "CANCELED": message.status.CANCELED,
            "TIMED_OUT": message.status.TIMED_OUT,
            "UNCERTAIN": message.status.UNCERTAIN,
        }.get(result.outcome, message.status.UNSPECIFIED)
        message.status.error_code = result.error_code
        message.status.detail = result.detail
        message.object_hold_state = result.hold_state
        message.attempt_count = len(result.attempts)
        message.usage = self._attempt_usage_messages_from_result(result)
        message.need_reobservation_move = result.need_reobservation_move
        message.observation_reason = result.observation_reason
        return message

    def _attempt_usage_messages_from_result(self, result: ExecutionResult):
        """캐시된 결과도 동일한 AttemptUsage 형식으로 반환한다."""

        from ax_interfaces.msg import AttemptUsage

        usage = []
        for attempt in result.attempts:
            record = AttemptUsage()
            record.budget_grant_id = attempt.budget_grant_id
            record.execution_id = attempt.execution_id
            record.attempt_index = attempt.attempt_index
            record.kind = attempt.kind
            record.state = {
                "STARTED": AttemptUsage.STARTED,
                "FINISHED": AttemptUsage.FINISHED,
                "UNCERTAIN": AttemptUsage.UNCERTAIN,
            }.get(attempt.state, AttemptUsage.UNSPECIFIED)
            record.elapsed_s = float(attempt.elapsed_s)
            usage.append(record)
        return usage

    def _finish(self, goal_handle, execution, result: ExecutionResult):
        """결과를 저장하고 Action을 종료한다."""

        if execution.attempts and execution.attempts[-1].state == "STARTED":
            attempt_state = "UNCERTAIN" if result.outcome == "UNCERTAIN" else "FINISHED"
            self.machine.finish_attempt(
                execution.goal.execution_id,
                attempt_state,
                _boot_now(),
                result.error_code,
            )
        final = self.machine.finish(execution.goal.execution_id, result)
        message = self._result_message(final)
        if final.outcome == "SUCCEEDED":
            goal_handle.succeed()
        elif final.outcome == "CANCELED":
            goal_handle.canceled()
        else:
            goal_handle.abort()
        self.active_goal = None
        return message

    def _finish_contact(self, goal, goal_handle, execution, attached, sample, reason, retreat, anchors):
        hold = C4StateMachine.HELD if attached else C4StateMachine.RELEASED
        self._publish_hold(goal, hold, reason, evidence_valid=not self.mock_execution, sample=sample)
        if retreat is None:
            return ExecutionResult("SUCCEEDED", hold_state=hold)
        ok, reason = self._call_arm(goal, goal_handle, execution, retreat,
                                    expected_attachment=attached, anchors=anchors)
        if not ok:
            # Contact already happened. Do not retry PICK/PLACE or issue an automatic release.
            trusted, evidence = self._verify_attach(goal.object_id, attached)
            if not trusted:
                hold = C4StateMachine.UNKNOWN_HOLD
                self._publish_hold(goal, hold, evidence)
            return ExecutionResult("UNCERTAIN", reason, "Post-contact retreat was not confirmed",
                                   hold_state=hold)
        return ExecutionResult("SUCCEEDED", hold_state=hold)

    def _run_one_attempt(self, goal: GoalSnapshot, goal_handle, execution, plan=None) -> ExecutionResult:
        """현재 예산으로 PICK 또는 PLACE 한 번을 실행한다.

        부착 결과를 확인하지 못하면 성공으로 올리지 않고 UNCERTAIN으로 남긴다.
        이 함수는 차체를 움직이거나 자동 RELEASE를 수행하지 않는다.
        """

        approach = plan.approach if plan is not None else None
        retreat = plan.retreat if self.execute_post_contact and plan is not None else None
        anchors = ()
        if self.execute_post_contact and plan is not None:
            anchors = ((self.robot_id, plan.base_anchor),)
            if plan.peer_anchor is not None:
                anchors += (plan.peer_anchor,)
        if not self.mock_execution:
            holding = goal.operation == ManipulateObject.Goal.PLACE
            trusted, reason = self._wait_tool_state(goal, goal_handle, execution, holding)
            if not trusted:
                return ExecutionResult("UNCERTAIN", reason, "Initial tool state is not confirmed")
        if goal.operation == ManipulateObject.Goal.PICK:
            execution.phase = Phase.PICKING
            self._publish_feedback(goal_handle, Phase.PICKING, 0.3, execution)
            ok, reason = self._call_arm(goal, goal_handle, execution, approach, anchors=anchors)
            if not ok:
                outcome = "UNCERTAIN" if reason == "CANCEL_UNCERTAIN" else (
                    "CANCELED" if reason == "CANCELED" else "FAILED")
                return ExecutionResult(outcome, reason, "A4 arm execution failed")
            execution.phase = Phase.ATTACHING
            self._publish_feedback(goal_handle, Phase.ATTACHING, 0.55, execution)
            if not self.mock_execution:
                empty, reason = self._wait_tool_state(goal, goal_handle, execution, False)
                if not empty:
                    return ExecutionResult("UNCERTAIN", reason, "Tool became unconfirmed before attach")
            cursor, since = self._attach_cursor(), _boot_now()
            ok, reason = self._call_tool(
                goal, ToolCommand.Request.ATTACH, goal_handle, execution)
            if not ok:
                outcome = "UNCERTAIN" if reason == "CANCEL_UNCERTAIN" else (
                    "CANCELED" if reason == "CANCELED" else "FAILED")
                return ExecutionResult(outcome, reason, "A2 rejected attach")
            execution.phase = Phase.VERIFYING_PICK
            ok, reason, sample = self._wait_attach_change(goal, goal_handle, execution, True, cursor, since)
            if not ok:
                self._publish_hold(goal, C4StateMachine.UNKNOWN_HOLD, reason)
                return ExecutionResult(
                    "UNCERTAIN", reason, "PICK result is not confirmed",
                    need_reobservation_move=True,
                    observation_reason="NEED_REOBSERVATION_MOVE",
                )
            return self._finish_contact(goal, goal_handle, execution, True, sample, reason, retreat, anchors)

        execution.phase = Phase.PLACING
        self._publish_feedback(goal_handle, Phase.PLACING, 0.45, execution)
        ok, reason = self._call_arm(goal, goal_handle, execution, approach, anchors=anchors)
        if not ok:
            outcome = "UNCERTAIN" if reason == "CANCEL_UNCERTAIN" else (
                "CANCELED" if reason == "CANCELED" else "FAILED")
            return ExecutionResult(outcome, reason, "A4 arm execution failed")
        execution.phase = Phase.RELEASING
        self._publish_feedback(goal_handle, Phase.RELEASING, 0.7, execution)
        if not self.mock_execution:
            held, reason = self._wait_tool_state(goal, goal_handle, execution, True)
            if not held:
                return ExecutionResult("UNCERTAIN", reason, "Target was not confirmed held before release")
        cursor, since = self._attach_cursor(), _boot_now()
        ok, reason = self._call_tool(
            goal, ToolCommand.Request.RELEASE, goal_handle, execution)
        if not ok:
            outcome = "UNCERTAIN" if reason == "CANCEL_UNCERTAIN" else (
                "CANCELED" if reason == "CANCELED" else "FAILED")
            return ExecutionResult(outcome, reason, "A2 rejected release")
        execution.phase = Phase.VERIFYING_PLACE
        ok, reason, sample = self._wait_attach_change(goal, goal_handle, execution, False, cursor, since)
        if not ok:
            self._publish_hold(goal, C4StateMachine.UNKNOWN_HOLD, reason)
            return ExecutionResult(
                "UNCERTAIN", reason, "PLACE result is not confirmed",
                need_reobservation_move=True,
                observation_reason="NEED_REOBSERVATION_MOVE",
            )
        return self._finish_contact(goal, goal_handle, execution, False, sample, reason, retreat, anchors)

    def _execute(self, goal_handle):
        """PICK/PLACE 전체 실행 순서.

        순서가 중단되면 새 하위 명령을 만들지 않고 실패 이유를 결과로
        남긴다. 취소 시에는 안전 정책상 자동 RELEASE를 하지 않는다.
        """

        goal = self._snapshot(goal_handle)
        peer_check = self._verify_peer_task(goal)
        if not peer_check.ok:
            goal_handle.abort()
            return self._result_message(
                ExecutionResult("FAILED", peer_check.reason_code, peer_check.detail))
        if goal.peer_robot_id:
            goal = replace(goal, peer_verified=True)
        execution, cached, validation = self.machine.accept(goal)
        if cached is not None:
            message = self._result_message(cached)
            if cached.outcome == "SUCCEEDED":
                goal_handle.succeed()
            elif cached.outcome == "CANCELED":
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return message
        if execution is None:
            goal_handle.abort()
            return self._result_message(ExecutionResult("FAILED", validation.reason_code, validation.detail))

        self.active_goal = goal_handle
        self._publish_feedback(goal_handle, Phase.CHECKING, 0.05, execution)
        if goal.has_candidate_preference:
            if self._candidate_hint_matches(goal_handle.request):
                self.get_logger().debug("Candidate preference matches the requested target")
            else:
                self.get_logger().info("Candidate preference ignored; checking the verified requested target")
        plan = None
        if not self.mock_execution:
            plan = self.trajectory_catalog.resolve_plan(goal_handle.request)
            incomplete = self.execute_post_contact and plan is not None and (
                plan.retreat is None or plan.base_anchor is None
                or bool(goal.peer_robot_id) != bool(plan.peer_anchor)
                or (plan.peer_anchor is not None and plan.peer_anchor[0] != goal.peer_robot_id))
            if plan is None or incomplete:
                return self._finish(goal_handle, execution, ExecutionResult(
                    "FAILED", "TRAJECTORY_UNAVAILABLE",
                    "The verified segments for this execution and target pose are incomplete"))

        execution.phase = Phase.REQUESTING_LEASE
        self._publish_feedback(goal_handle, Phase.REQUESTING_LEASE, 0.1, execution)
        grant = self._request_lease(goal, execution)
        if grant is None:
            return self._finish(goal_handle, execution, ExecutionResult(
                "UNCERTAIN", "LEASE_RESYNC_UNCERTAIN", "A3 lease response was not received"))
        lease_check = self.machine.set_lease(
            goal.execution_id, grant, _boot_now())
        if not lease_check.ok:
            return self._finish(goal_handle, execution, ExecutionResult(
                "FAILED", lease_check.reason_code, lease_check.detail))
        if execution.revoke_reason:
            return self._finish(goal_handle, execution, ExecutionResult(
                "FAILED", execution.revoke_reason, "lease was revoked before execution"))
        if goal_handle.is_cancel_requested:
            self.machine.request_cancel(goal.execution_id)
            return self._finish(goal_handle, execution, ExecutionResult(
                "CANCELED", "CANCELED", "cancelled before physical execution"))

        # 물리 시도마다 남은 lease와 budget을 확인한다. 실패가 확정된 경우에만
        # 남은 GRASP_ATTEMPT 예산으로 재시도하고, UNKNOWN/CANCELED는 재시도하지 않는다.
        while True:
            runtime = self._ensure_runtime(goal, execution)
            if not runtime.ok:
                return self._finish(goal_handle, execution, ExecutionResult(
                    "UNCERTAIN" if runtime.reason_code == "LEASE_RESYNC_UNCERTAIN" else "FAILED",
                    runtime.reason_code, runtime.detail))
            attempt_check = self.machine.start_attempt(
                goal.execution_id, _boot_now())
            if not attempt_check.ok:
                return self._finish(goal_handle, execution, ExecutionResult(
                    "FAILED", attempt_check.reason_code, attempt_check.detail))
            self.attempt_started_ros_time = self.get_clock().now().to_msg()
            execution.attempts[-1] = replace(
                execution.attempts[-1],
                started_at_ros_s=(
                    self.attempt_started_ros_time.sec
                    + self.attempt_started_ros_time.nanosec / 1e9),
            )
            result = self._run_one_attempt(goal, goal_handle, execution, plan)
            if result.outcome != "FAILED":
                return self._finish(goal_handle, execution, result)

            remaining_attempts = any(
                budget.kind == "GRASP_ATTEMPT"
                and goal.execution_id in budget.allowed_execution_ids
                and execution.attempt_count < budget.granted_attempts
                for budget in goal.budgets
            )
            if not remaining_attempts:
                return self._finish(goal_handle, execution, result)
            # A lease 거부·권한 오류는 재시도하지 않는다. 물리 하위 동작이
            # 명확히 실패했고 lease가 유효한 경우에만 다음 예산을 사용한다.
            if result.error_code in {
                "LEASE_EXPIRED", "LEASE_REVOKED", "GOAL_MISMATCH",
                "AUTHORITY_INVALID", "TRAJECTORY_UNAVAILABLE",
            }:
                return self._finish(goal_handle, execution, result)


def main(args=None):
    """ROS2 실행 진입점."""

    rclpy.init(args=args)
    node = ManipulateObjectServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
