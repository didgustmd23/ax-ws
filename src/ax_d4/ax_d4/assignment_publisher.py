"""D2 배정 상태를 A3 assignment-check 응답으로 변환하는 D4 publisher."""

from dataclasses import dataclass
import time
from typing import Optional
from uuid import uuid4

from ax_interfaces.msg import AssignmentCheckRequest, AssignmentCheckResponse, GroupTaskList
import rclpy
from rcl_interfaces.msg import Parameter
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


@dataclass
class TaskSnapshot:
    """D2 최신 상태와 D4 수신 시각을 함께 보관합니다."""

    message: Optional[GroupTaskList] = None
    received_boottime_s: float = 0.0


def boottime_seconds() -> float:
    """D2 상태 침묵 시간은 ROS sim time이 아닌 CLOCK_BOOTTIME으로 측정합니다."""
    return time.clock_gettime(time.CLOCK_BOOTTIME)


class AssignmentChecker:
    """D2 상태와 A3 요청을 기존 assignment 계약으로 대조합니다."""

    def __init__(self, d_session_id: str, task_ttl_s: float = 3.0,
                 validity_s: float = 2.0):
        self.d_session_id = d_session_id
        self.task_ttl_s = float(task_ttl_s)
        self.validity_s = float(validity_s)
        self.sequence = 0
        self.snapshot = TaskSnapshot()

    def update(self, message: GroupTaskList, received_boottime_s: float) -> None:
        # D2 메시지의 상태와 수신 단조시각을 같이 저장해 sim time 회귀와
        # 프로세스 침묵을 각각 검증할 수 있게 합니다.
        self.snapshot = TaskSnapshot(message, received_boottime_s)

    def _response(self, request, *, valid: bool, task_state: str = "",
                  reason_code: str = "", validity_s: float = 0.0,
                  generation: int = 0) -> AssignmentCheckResponse:
        self.sequence += 1
        response = AssignmentCheckResponse()
        response.request_id = request.request_id
        response.a_session_id = request.a_session_id
        response.d_session_id = self.d_session_id
        response.assignment_generation = generation
        response.sequence = self.sequence
        response.valid = valid
        response.validity_s = max(0.0, float(validity_s))
        response.task_state = task_state
        response.reason_code = reason_code
        return response

    def check(self, request: AssignmentCheckRequest,
              now_boottime_s: float) -> AssignmentCheckResponse:
        # 식별자와 세대가 없으면 어떤 배정도 승인하지 않습니다.
        if not request.request_id or not request.a_session_id:
            return self._response(request, valid=False, reason_code="REQUEST_INVALID")
        if not request.robot_id or not request.assignment_id:
            return self._response(request, valid=False, reason_code="ASSIGNMENT_INVALID")
        if request.assignment_generation <= 0:
            return self._response(request, valid=False, reason_code="GENERATION_INVALID")

        message = self.snapshot.message
        if message is None:
            return self._response(request, valid=False,
                                  reason_code="TASK_STATE_UNAVAILABLE")
        if not message.meta.valid:
            return self._response(
                request, valid=False,
                reason_code=message.meta.validity_reason or "TASK_STATE_INVALID")
        if not message.meta.source_session_id or message.meta.revision <= 0:
            return self._response(request, valid=False,
                                  reason_code="TASK_STATE_METADATA_INVALID")
        age_s = now_boottime_s - self.snapshot.received_boottime_s
        if age_s < 0.0 or age_s > self.task_ttl_s:
            return self._response(request, valid=False, reason_code="TASK_STATE_STALE")

        task = next((item for item in message.tasks
                     if item.assignment_id == request.assignment_id
                     and item.assignment_generation == request.assignment_generation
                     and request.robot_id in (item.manipulator_robot_id,
                                              item.transporter_robot_id)), None)
        if task is None:
            return self._response(request, valid=False,
                                  reason_code="ASSIGNMENT_NOT_FOUND")
        if task.deferred:
            return self._response(
                request, valid=False, task_state=str(task.state),
                reason_code="ASSIGNMENT_DEFERRED",
                generation=task.assignment_generation)
        if task.state not in (2, 3):
            return self._response(
                request, valid=False, task_state=str(task.state),
                reason_code="ASSIGNMENT_NOT_ACTIVE",
                generation=task.assignment_generation)

        granted_s = min(self.validity_s, self.task_ttl_s - age_s)
        return self._response(
            request, valid=granted_s > 0.0, task_state=str(task.state),
            validity_s=granted_s, generation=task.assignment_generation)


class AssignmentPublisher(Node):
    """D2 GroupTaskList를 받아 A3 robot별 assignment-check 응답을 발행합니다."""

    def __init__(self):
        super().__init__(
            "d4_assignment_publisher",
            parameter_overrides=[Parameter(name="use_sim_time", value=True)],
        )
        # 상태 입력과 응답 만료는 기존 D2/D4 계약의 기본 토픽과 시간을 사용합니다.
        topic = self.declare_parameter("tasks_topic", "/ax/fleet/tasks").value
        robot_ids = self.declare_parameter("robot_ids", ["robot_1", "robot_2"]).value
        task_ttl_s = self.declare_parameter("task_ttl_s", 3.0).value
        validity_s = self.declare_parameter("assignment_validity_s", 2.0).value
        self.session_id = uuid4().hex
        self.checkers = {
            robot_id: AssignmentChecker(self.session_id, task_ttl_s, validity_s)
            for robot_id in robot_ids
        }
        state_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        event_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(GroupTaskList, topic, self.on_tasks, state_qos)
        self._response_publishers = {}
        self._request_subscriptions = []
        for robot_id in self.checkers:
            prefix = f"/ax/{robot_id}/executor/assignment_check"
            self._response_publishers[robot_id] = self.create_publisher(
                AssignmentCheckResponse, prefix + "/response", event_qos)
            self._request_subscriptions.append(self.create_subscription(
                AssignmentCheckRequest, prefix + "/request",
                lambda request, expected=robot_id: self.on_request(request, expected),
                event_qos))

    def on_tasks(self, message: GroupTaskList) -> None:
        received_s = boottime_seconds()
        for checker in self.checkers.values():
            checker.update(message, received_s)

    def on_request(self, request: AssignmentCheckRequest, robot_id: str) -> None:
        checker = self.checkers.get(robot_id)
        if checker is None or request.robot_id != robot_id:
            return
        response = checker.check(request, boottime_seconds())
        self._response_publishers[robot_id].publish(response)


def main(args=None):
    rclpy.init(args=args)
    node = AssignmentPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
