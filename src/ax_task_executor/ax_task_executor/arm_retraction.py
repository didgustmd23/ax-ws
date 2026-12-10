"""A3가 실제 관절 피드백으로 후퇴 자세와 연속 정지를 함께 확인한다."""

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import threading


@dataclass(frozen=True)
class RetractionEvidence:
    """내부 관측 결과이며 Action 성공이나 주행 허가를 뜻하지 않는다."""

    # Q11: reason은 A3 내부 진단 이름이다. ResultStatus·validity_reason·공유 응답에
    # 그대로 옮기기 전 외부 의미·소비자 동작을 정하고 D-13 제안/검토를 거쳐야 한다.
    state: str
    reason: str


class ArmRetractionObserver:
    """승인된 후퇴 자세가 없거나 피드백이 불명확하면 완료를 확정하지 않는다."""

    FEEDBACK_TTL_S = 0.3
    MAX_CLOCK_LEAD_S = 0.05
    MAX_PENDING_SAMPLES = 32

    def __init__(self, names=(), positions=(), approved=False, tolerance=0.02):
        # 목표 관절값을 임의의 0으로 채우지 않는다. 실제 모델 담당자의 승인값이 필요하다.
        self.names = tuple(names)
        self.positions = tuple(positions)
        self.approved = approved
        self.tolerance = tolerance
        if (len(self.names) != len(self.positions) or len(set(self.names)) != len(self.names)
                or any(not name for name in self.names)
                or any(not math.isfinite(x) for x in self.positions)
                or not math.isfinite(tolerance) or tolerance <= 0):
            raise ValueError('invalid retraction configuration')
        if approved and not self.names:
            raise ValueError('approved retraction needs joint targets')
        self.lock = threading.Lock()
        self.since = None
        self.last_stamp = None
        self.received = None
        self.pending = deque()
        self.evidence = RetractionEvidence('UNKNOWN', 'NO_JOINT_FEEDBACK')

    def update(self, message, ros_now, steady_now):
        """표본의 시각·필수 관절·자세·실측 속도를 검증한 뒤 연속 구간을 갱신한다."""
        with self.lock:
            return self._update(message, ros_now, steady_now)

    def _update(self, message, ros_now, steady_now):
        # ROS 시각은 센서 stamp 대조, 단조 시각은 수신 중단 감시에만 사용한다.
        if not self.approved:
            return self._reset('POSE_NOT_APPROVED')
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if (not all(math.isfinite(x) for x in (stamp, ros_now, steady_now))
                or stamp <= 0 or not 0 <= message.header.stamp.nanosec < 1_000_000_000
                or stamp - ros_now > self.MAX_CLOCK_LEAD_S or ros_now - stamp > self.FEEDBACK_TTL_S
                or (self.last_stamp is not None and ros_now < self.last_stamp)):
            return self._reset('JOINT_STAMP_INVALID')
        previous = self.pending[-1][0] if self.pending else self.last_stamp
        if previous is not None and stamp <= previous:
            return self._reset('JOINT_STAMP_NOT_INCREASING')
        names = tuple(message.name)
        if (len(set(names)) != len(names) or len(message.position) != len(names)
                or len(message.velocity) != len(names)
                or not set(self.names).issubset(names)):
            return self._reset('JOINT_FIELDS_INVALID')
        values = [(message.position[names.index(n)], message.velocity[names.index(n)])
                  for n in self.names]
        if any(not math.isfinite(x) for pair in values for x in pair):
            return self._reset('JOINT_VALUE_INVALID')
        reason = ('POSE_MISMATCH' if any(abs(p - target) > self.tolerance
                                         for (p, _), target in zip(values, self.positions)) else
                  'ARM_MOVING' if any(abs(v) > 0.01 for _, v in values) else '')
        if len(self.pending) >= self.MAX_PENDING_SAMPLES:
            return self._reset('JOINT_FEEDBACK_STALE')
        # /joint_states가 /clock보다 먼저 도착할 수 있다. ROS 시간이 표본에 도달할 때까지 보류한다.
        self.pending.append((stamp, steady_now, reason))
        return self._evaluate(ros_now, steady_now)

    def _apply_sample(self, stamp, steady, reason):
        # 표본 누락 구간까지 정지한 것으로 계산하지 않는다.
        if (self.last_stamp is None or stamp - self.last_stamp > self.FEEDBACK_TTL_S
                or self.received is None or steady - self.received > self.FEEDBACK_TTL_S):
            self.since = None
        self.last_stamp, self.received = stamp, steady
        if reason:
            self.since = None
            self.evidence = RetractionEvidence('NOT_RETRACTED', reason)
        else:
            # D-06: 자세 일치와 팔 속도 ≤ 0.01 rad/s가 함께 0.5초 이어져야 한다.
            if self.since is None:
                self.since = stamp
            complete = stamp - self.since >= 0.5
            self.evidence = RetractionEvidence(
                'RETRACTED' if complete else 'UNKNOWN',
                'CONFIRMED' if complete else 'STOP_WINDOW_INCOMPLETE')

    def _evaluate(self, ros_now, steady_now):
        if (not math.isfinite(ros_now) or not math.isfinite(steady_now)
                or (self.last_stamp is not None and ros_now < self.last_stamp)
                or (self.pending and not 0 <= steady_now - self.pending[0][1]
                    <= self.FEEDBACK_TTL_S)):
            return self._reset('JOINT_FEEDBACK_STALE')
        while self.pending and self.pending[0][0] <= ros_now:
            stamp, received, reason = self.pending.popleft()
            if (ros_now - stamp > self.FEEDBACK_TTL_S
                    or steady_now - received > self.FEEDBACK_TTL_S):
                return self._reset('JOINT_FEEDBACK_STALE')
            self._apply_sample(stamp, received, reason)
        if self.last_stamp is None and self.pending:
            return RetractionEvidence('UNKNOWN', 'JOINT_FEEDBACK_AWAITING_CLOCK')
        if (self.received is None or self.last_stamp is None
                or not 0 <= steady_now - self.received <= self.FEEDBACK_TTL_S
                or not 0 <= ros_now - self.last_stamp <= self.FEEDBACK_TTL_S):
            return self._reset('JOINT_FEEDBACK_STALE')
        if any(reason for _, _, reason in self.pending):
            return RetractionEvidence('UNKNOWN', 'JOINT_FEEDBACK_AWAITING_CLOCK')
        return self.evidence

    def snapshot(self, ros_now, steady_now):
        """마지막 성공 표본도 만료되거나 시계가 되돌아가면 완료 근거로 쓰지 않는다."""
        with self.lock:
            if not self.approved:
                return self._reset('POSE_NOT_APPROVED')
            return self._evaluate(ros_now, steady_now)

    def restart_window(self):
        """새 후퇴 명령 이전의 완료 관측을 새 명령의 성공 근거로 재사용하지 않습니다."""
        with self.lock:
            return self._reset('NO_JOINT_FEEDBACK')

    def _reset(self, reason):
        """잘못된 표본은 이전의 완료 판정과 연속 정지 구간을 모두 무효화한다."""
        self.since = self.last_stamp = self.received = None
        self.pending.clear()
        self.evidence = RetractionEvidence('UNKNOWN', reason)
        return self.evidence


def load_retraction_profiles(path, robots):
    profiles = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(profiles, dict) or not profiles or not set(profiles) <= set(robots):
        raise ValueError('arm profiles must be keyed by configured robot IDs')
    verified = {}
    for robot, profile in profiles.items():
        if (not isinstance(profile, dict) or profile.get('approved') is not True
                or not isinstance(profile.get('names'), list)
                or not isinstance(profile.get('positions'), list)):
            raise ValueError(f'approved retraction profile required for {robot}')
        observer = ArmRetractionObserver(profile['names'], profile['positions'], True,
                                         profile.get('tolerance', 0.02))
        verified[robot] = observer
    return verified
