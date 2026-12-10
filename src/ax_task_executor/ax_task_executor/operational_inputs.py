"""실제 A3 작업이 소비하는 D2 배정 목록과 A4 정지 관측을 읽기 전용으로 검사합니다."""

from copy import deepcopy
import math
import threading
import time

from ax_interfaces.msg import ActuationState, GroupTaskStatus, LoadState


class OperationalInputs:
    """수신 성공을 승인·정지 성공으로 바꾸지 않고 원본 시각과 출처를 함께 검사합니다."""

    def __init__(self, robot_id, now_ns, clock=time.monotonic):
        """ROS 시각은 관측 신선도, 단조 시각은 수신 중단과 취소 이후 관측에 사용합니다."""
        self.robot_id, self.now_ns, self.clock = robot_id, now_ns, clock
        self.lock = threading.RLock()
        self.values = {}
        self.order = {}
        self.retired = {'tasks': set(), 'stop': set(), 'hold': set(), 'load': set()}

    def _stamp(self, meta):
        """비정규 nanosec를 정상 초로 합산하지 않습니다."""
        stamp = meta.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            return 0
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def _fresh(self, meta, ttl, schema):
        """미확인·미래·만료·출처 누락 상태는 실제 작업의 근거로 쓰지 않습니다."""
        stamp = self._stamp(meta)
        return (meta.valid and meta.schema_version == schema and meta.revision > 0
                and bool(meta.source_id.strip()) and bool(meta.source_session_id.strip())
                and stamp > 0 and 0 <= self.now_ns() - stamp < ttl)

    def _receive(self, channel, message, ttl, schema):
        """이전 세션·역순 메시지가 현재 정상 관측을 덮어쓰지 못하게 합니다."""
        with self.lock:
            meta = message.meta
            if not self._fresh(meta, ttl, schema):
                self.values.pop(channel, None)
                return
            previous = self.order.get(channel)
            session, stamp = meta.source_session_id, self._stamp(meta)
            if session in self.retired[channel]:
                return
            if previous and session == previous[0]:
                if meta.revision < previous[1] or stamp < previous[2]:
                    return
            elif previous:
                if len(self.retired[channel]) >= 64:
                    self.values.pop(channel, None)
                    return
                self.retired[channel].add(previous[0])
            self.order[channel] = (session, meta.revision, stamp)
            self.values[channel] = (deepcopy(message), self.clock())

    def on_tasks(self, message):
        """운영 D2 목록만 소비하며 transfer_state나 배정을 발행·변경하지 않습니다."""
        self._receive('tasks', message, 3_000_000_000, 1)

    def on_stop(self, message):
        """대상 로봇의 실제 Schema 2 정지 관측만 보관합니다."""
        if message.robot_id == self.robot_id:
            self._receive('stop', message, 300_000_000, 2)

    def on_load(self, message):
        if message.robot_id == self.robot_id:
            self._receive('load', message, 500_000_000, 1)

    def load_state_after(self, object_id, steady, ros_ns):
        with self.lock:
            value = self.values.get('load')
            if value is None:
                return LoadState.UNKNOWN
            message, received = value
            if (message.object_id != object_id or received <= steady
                    or self._stamp(message.meta) <= ros_ns
                    or not 0 <= self.clock() - received < 0.5
                    or not self._fresh(message.meta, 500_000_000, 1)
                    or message.source not in (
                        LoadState.SOURCE_SENSOR, LoadState.SOURCE_GROUND_TRUTH,
                        LoadState.SOURCE_COMBINED)):
                return LoadState.UNKNOWN
            if message.state == LoadState.STOWED and not message.in_zone:
                return LoadState.UNKNOWN
            if message.state == LoadState.EMPTY and (message.contact or message.in_zone):
                return LoadState.UNKNOWN
            return message.state

    def on_hold(self, message):
        if (message.robot_id == self.robot_id
                and message.meta.source_id == 'c4_manipulate_object_server'):
            self._receive('hold', message, 500_000_000, 1)

    def hold_revision(self):
        with self.lock:
            value = self.order.get('hold')
            return None if value is None else value[:2]

    def confirms_hold(self, object_id, state, after_ns, after_wall, previous):
        with self.lock:
            value = self.values.get('hold')
            if value is None:
                return False
            message, received = value
            current = (message.meta.source_session_id, message.meta.revision)
            return (
                current != previous and message.object_id == object_id
                and message.state == state and bool(message.evidence)
                and not message.evidence.startswith('MOCK')
                and self._fresh(message.meta, 500_000_000, 1)
                and self._stamp(message.meta) > after_ns
                and received > after_wall and 0 <= self.clock() - received < 0.5)

    def matches(self, request, *, pending_transfer=False):
        """현재 작업·배정·역할·상대 로봇이 Goal과 맞는지 수락과 실행 중에 확인합니다."""
        with self.lock:
            value = self.values.get('tasks')
            if value is None:
                return False
            message, received = value
            if (not self._fresh(message.meta, 3_000_000_000, 1)
                    or not 0 <= self.clock() - received < 3.0):
                return False
            ref = request.execution
            matches = [task for task in message.tasks if task.task_id == ref.task_id]
            if len(matches) != 1:
                return False
            task = matches[0]
            peer_ok = (request.peer_robot_id == task.transporter_robot_id
                       if request.peer_robot_id else not ref.transfer_id)
            role_ok = task.manipulator_robot_id == self.robot_id
            handoff_phases = (
                (GroupTaskStatus.TRANSFER_UNKNOWN,) if pending_transfer else (
                    GroupTaskStatus.TRANSFER_LOCKED,
                    GroupTaskStatus.TRANSFER_IN_PROGRESS))
            if ref.operation in ('LOCK_HANDOFF', 'UNLOCK_HANDOFF', 'CONFIRM_LOAD'):
                transporter = self.robot_id == task.transporter_robot_id
                role_ok = transporter or (role_ok and ref.operation != 'CONFIRM_LOAD')
                expected_peer = (
                    task.manipulator_robot_id if transporter
                    else task.transporter_robot_id)
                peer_ok = (bool(expected_peer) and request.peer_robot_id == expected_peer
                           and task.object_id == request.object_id)
                if ref.operation == 'LOCK_HANDOFF':
                    if pending_transfer:
                        peer_ok = peer_ok and task.transfer_state in (
                            GroupTaskStatus.TRANSFER_NONE, GroupTaskStatus.TRANSFER_UNLOCKED)
                    else:
                        peer_ok = peer_ok and task.transfer_state in (
                            GroupTaskStatus.TRANSFER_UNKNOWN, GroupTaskStatus.TRANSFER_LOCKED,
                            GroupTaskStatus.TRANSFER_IN_PROGRESS)
                else:
                    peer_ok = peer_ok and task.transfer_state in handoff_phases
            if ref.operation in ('PICK_AND_STOW', 'UNLOAD_AND_PLACE'):
                peer_ok = (peer_ok and bool(request.peer_robot_id)
                           and task.object_id == request.object_id
                           and task.transfer_state in handoff_phases)
            return (task.team_id == ref.team_id and task.task_revision == ref.task_revision
                    and task.assignment_generation == ref.assignment_generation
                    and role_ok and peer_ok
                    and (not ref.transfer_id or task.transfer_id == ref.transfer_id
                         or (pending_transfer and ref.operation == 'LOCK_HANDOFF'))
                    and task.state in (GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)
                    and not task.hold_ids and not task.deferred)

    def is_transporter(self, request):
        with self.lock:
            if not self.matches(request):
                return False
            snapshot, _ = self.values['tasks']
            return any(task.task_id == request.execution.task_id
                       and task.transporter_robot_id == self.robot_id for task in snapshot.tasks)

    def stopped_after(self, steady, ros_ns, *, handoff_locked=False):
        """취소 이후의 최신 실제 정지 관측이어야 CANCELED 등 확정 종료에 사용합니다."""
        with self.lock:
            value = self.values.get('stop')
            if value is None:
                return False
            message, received = value
            speeds = (message.linear_speed, message.angular_speed, message.max_joint_speed)
            return (received > steady and self._stamp(message.meta) > ros_ns
                    and 0 <= self.clock() - received < 0.3
                    and self._fresh(message.meta, 300_000_000, 2)
                    and message.state == ActuationState.STOPPED
                    and (not handoff_locked or (
                        not message.drive_allowed and 'HANDOFF_LOCK' in message.block_reasons
                        and message.meta.source_id == 'a4_safety_gate'))
                    and all(math.isfinite(v) and v >= 0 for v in speeds)
                    and speeds[0] <= 0.01 and speeds[1] <= 0.02 and speeds[2] <= 0.01)
