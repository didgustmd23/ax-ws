"""A4 W3 안전 감독기의 ROS 비의존 판단 규칙.

이 모듈은 ROS 메시지를 직접 만들지 않는다. 시계, 상태 스트림, 고장 래치,
정지 확인, 재시작 예산을 순수 Python 값으로 판단하여 단위 시험과 실제 ROS
연결부가 같은 안전 규칙을 사용하게 한다.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import json
import math
from pathlib import Path
from typing import Dict, Iterable, Optional


# ROS 시계 검증 결과. UNKNOWN은 아직 판단에 필요한 관찰 창이 채워지지 않은 상태다.
class TimeState(str, Enum):
    UNKNOWN = "UNKNOWN"
    RUNNING = "RUNNING"
    PAUSED = "PAUSED"
    REVERSED = "REVERSED"
    RTF_OUT_OF_RANGE = "RTF_OUT_OF_RANGE"


# A4 감독기의 고장 감지, 정지 확인, 복구 검사를 표현하는 상태.
class SupervisorState(str, Enum):
    CLEAR = "CLEAR"
    SAFE_STOP_PENDING = "SAFE_STOP_PENDING"
    SAFE_STOP = "SAFE_STOP"
    RECOVERY_CHECK = "RECOVERY_CHECK"
    FAULT_LATCHED = "FAULT_LATCHED"


@dataclass(frozen=True)
class ClockVerdict:
    # ClockMonitor가 계산한 상태와 사람이 읽을 수 있는 원인 코드.
    state: TimeState
    measured_rtf: float = 0.0
    reason: str = ""


class ClockMonitor:
    """/clock의 역행·정지·RTF를 측정한다.

    wall_time은 실제 경과 시간, sim_time은 ROS 시뮬레이션 시간이다.
    처음 들어온 표본은 비교 기준만 만들므로 RUNNING으로 확정하지 않는다.
    """

    def __init__(self, window_s: float = 5.0, pause_s: float = 3.0,
                 min_rtf: float = 0.5, max_rtf: float = 1.5) -> None:
        self.window_s = window_s
        self.pause_s = pause_s
        self.min_rtf = min_rtf
        self.max_rtf = max_rtf
        self._previous: Optional[tuple[float, float]] = None
        self._window_start: Optional[tuple[float, float]] = None
        self._last_progress_wall: Optional[float] = None
        self._verdict = ClockVerdict(TimeState.UNKNOWN, reason="CLOCK_WARMUP")

    def check(self, wall_time: float) -> ClockVerdict:
        """새 /clock 메시지가 없어도 벽시계로 진행 정체를 확인한다."""
        if self._last_progress_wall is None:
            self._last_progress_wall = wall_time
        elif (self._verdict.state is not TimeState.PAUSED
              and wall_time - self._last_progress_wall >= self.pause_s):
            self._verdict = ClockVerdict(TimeState.PAUSED, reason="CLOCK_PAUSED")
        return self._verdict

    def _start_window(self, sample: tuple[float, float], verdict: ClockVerdict) -> ClockVerdict:
        self._previous = self._window_start = sample
        self._last_progress_wall = sample[1]
        self._verdict = verdict
        return verdict

    def observe(self, sim_time: float, wall_time: float) -> ClockVerdict:
        """새 시계 표본을 검사하고 현재 TimeValidity 상태를 반환한다."""
        valid_wall = math.isfinite(wall_time)
        if not math.isfinite(sim_time) or not valid_wall or sim_time <= 0:
            self._previous = self._window_start = None
            self._verdict = ClockVerdict(TimeState.UNKNOWN, reason="CLOCK_INVALID")
            if valid_wall:
                return self.check(wall_time)
            self._last_progress_wall = None
            return self._verdict

        current = (sim_time, wall_time)
        if self._previous is None:
            return self._start_window(current, ClockVerdict(TimeState.UNKNOWN, reason="CLOCK_WARMUP"))
        previous_sim, previous_wall = self._previous
        if wall_time < previous_wall:
            return self._start_window(current, ClockVerdict(TimeState.UNKNOWN, reason="WALL_CLOCK_REVERSED"))
        if sim_time < previous_sim:
            return self._start_window(current, ClockVerdict(TimeState.REVERSED, reason="CLOCK_REVERSED"))

        if self.check(wall_time).state is TimeState.PAUSED:
            if sim_time > previous_sim:
                return self._start_window(current, ClockVerdict(TimeState.UNKNOWN, reason="CLOCK_WARMUP"))
            return self._verdict
        if sim_time > previous_sim:
            self._last_progress_wall = wall_time
        self._previous = current

        assert self._window_start is not None
        window_wall = wall_time - self._window_start[1]
        if window_wall < self.window_s:
            if self._verdict.reason == "CLOCK_WARMUP":
                self._verdict = ClockVerdict(TimeState.UNKNOWN, reason="CLOCK_WINDOW_WARMUP")
            return self._verdict

        measured = (sim_time - self._window_start[0]) / window_wall if window_wall > 0 else 0.0
        self._window_start = current
        if not math.isfinite(measured) or not self.min_rtf <= measured <= self.max_rtf:
            self._verdict = ClockVerdict(TimeState.RTF_OUT_OF_RANGE, measured, "RTF_OUT_OF_RANGE")
        else:
            self._verdict = ClockVerdict(TimeState.RUNNING, measured, "CLOCK_RUNNING")
        return self._verdict


@dataclass
class StreamStatus:
    # D2/D3/B3/B4 등 입력 스트림별 최신 수신 상태와 시각.
    last_time: Optional[float] = None
    valid: bool = False
    detail: str = ""

    def fresh(self, now: float, ttl_s: float) -> bool:
        # 마지막 유효 표본이 TTL 안에 있을 때만 신선한 입력으로 인정한다.
        return self.valid and self.last_time is not None and now - self.last_time <= ttl_s


@dataclass
class FaultRecord:
    # 래치된 고장의 원인, 발생 시각, 정지 확인 및 복구 시도 정보.
    code: str
    detail: str
    first_time: float
    last_time: float
    recovery_attempts: int = 0
    recovery_exhausted: bool = False
    stop_confirmed: bool = False


class RestartLedger:
    """재시작 횟수를 선택적으로 영속화한다.

    경로가 비어 있으면 파일을 만들지 않는다. 기본 max_attempts도 0으로 두어
    팀이 정한 재시작 정책 없이 자동 재시작이 일어나지 않게 한다.
    """

    def __init__(self, path: str = "") -> None:
        self.path = Path(path) if path else None
        self.counts: Dict[str, int] = {}
        if self.path and self.path.exists():
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
                self.counts = {str(k): int(v) for k, v in data.items()}
            except (OSError, ValueError, TypeError):
                self.counts = {}

    def count(self, key: str) -> int:
        # 저장된 재시작 횟수를 읽는다. 기록이 없으면 0회로 취급한다.
        return self.counts.get(key, 0)

    def record(self, key: str) -> int:
        # 한 번의 재시작 시도를 원자적으로 저장하고 새 횟수를 반환한다.
        value = self.count(key) + 1
        self.counts[key] = value
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_suffix(self.path.suffix + ".tmp")
            temporary.write_text(json.dumps(self.counts, sort_keys=True), encoding="utf-8")
            temporary.replace(self.path)
        return value


@dataclass
class SupervisorDecision:
    # 한 번의 A4 판단을 노드가 진단·차단 출력으로 변환할 수 있는 결과 묶음.
    state: SupervisorState
    fault_code: str = ""
    stop_confirmed: bool = False
    block_reasons: list[str] = field(default_factory=list)
    restart_allowed: bool = False


class SafetySupervisorRules:
    """A4가 독립적으로 유지해야 하는 고장·복구 상태 머신."""

    def __init__(self, robot_id: str, max_restart_attempts: int = 0,
                 ledger: Optional[RestartLedger] = None, stream_ttl_s: float = 0.5,
                 required_components: Optional[Iterable[str]] = None) -> None:
        self.robot_id = robot_id
        self.max_restart_attempts = max(0, int(max_restart_attempts))
        self.ledger = ledger or RestartLedger()
        self.stream_ttl_s = stream_ttl_s
        self.state = SupervisorState.CLEAR
        self.fault: Optional[FaultRecord] = None
        self.streams: Dict[str, StreamStatus] = {}
        self.time_verdict = ClockVerdict(TimeState.UNKNOWN, reason="CLOCK_WARMUP")
        self._actuation_stopped = False
        self._actuation_valid = False
        self._safety_valid = False
        self._local_task_active = False
        # 빈 목록은 아직 감독 대상이 설정되지 않았다는 뜻이다. 기본값으로
        # 특정 팀원의 노드 이름을 추측하지 않아 기존 개발 구성을 막지 않는다.
        self.required_components = self._normalize_components(required_components or ())

    @staticmethod
    def _normalize_components(components: Iterable[str]) -> tuple[str, ...]:
        """설정에서 받은 감독 대상 노드 이름을 중복 없이 고정한다.

        A4는 SROS2 keystore를 발급하거나 권한을 대신 검증하지 않는다.
        여기서 저장하는 이름은 외부 서비스 매니저가 heartbeat로 알려 줄
        프로세스의 식별자이며, 이름이 비어 있으면 감독 대상이 될 수 없다.
        """
        normalized = tuple(sorted({str(component).strip() for component in components}))
        if any(not component for component in normalized):
            raise ValueError("required component names must be non-empty")
        return normalized

    def set_required_components(self, components: Iterable[str]) -> None:
        """A4가 heartbeat를 기다릴 프로세스 목록을 설정한다.

        목록을 비우면 필수 프로세스 만료 검사를 하지 않는다. 목록에 이름이
        있는데 아직 heartbeat가 없거나 TTL을 넘기면 ``missing_required_components``
        가 그 이름을 반환하고, ROS 노드는 기존 ``PEER_STATE_STALE`` fault로
        차단한다.
        """
        self.required_components = self._normalize_components(components)

    def missing_required_components(self, now: float) -> tuple[str, ...]:
        """필수 heartbeat가 없거나 유효하지 않은 프로세스를 반환한다."""
        missing = []
        for component in self.required_components:
            stream = self.streams.get(f"process:{component}")
            if stream is None or not stream.fresh(now, self.stream_ttl_s):
                missing.append(component)
        return tuple(missing)

    def update_stream(self, name: str, now: float, valid: bool, detail: str = "") -> None:
        """노드/상태 스트림의 최신 수신 시각과 유효성을 저장한다."""
        self.streams[name] = StreamStatus(now, valid, detail)

    def update_heartbeat(self, component: str, now: float, healthy: bool = True) -> None:
        """외부 서비스 매니저가 전달한 핵심 프로세스 heartbeat를 기록한다.

        A4가 OS 프로세스를 직접 재시작하지 않도록 heartbeat 기록과 재시작
        실행을 분리했다. 실제 manager 연결 전에도 같은 규칙을 모의 입력으로
        시험할 수 있다.
        """
        self.update_stream(f"process:{component}", now, healthy)

    def update_actuation(self, now: float, valid: bool, stopped: bool) -> None:
        # ActuationState가 유효할 때만 실제 정지 확인값을 신뢰한다.
        self.update_stream("actuation_state", now, valid)
        self._actuation_valid = valid
        self._actuation_stopped = stopped if valid else False

    def update_safety(self, now: float, valid: bool, stop_required: bool = False) -> None:
        # B4 안전 상태의 유효성과 정지 요구 여부를 별도로 저장한다.
        self.update_stream("safety_state", now, valid, "STOP_REQUIRED" if stop_required else "")
        self._safety_valid = valid and not stop_required

    def set_local_task_active(self, active: bool) -> None:
        # 로컬 작업 중에는 원인이 해소돼 보여도 fault 해제를 허용하지 않는다.
        self._local_task_active = active

    def update_clock(self, verdict: ClockVerdict) -> None:
        # ClockMonitor의 최신 판정을 복구 조건과 주행 안전 판단에 사용한다.
        self.time_verdict = verdict

    def observe_fault(self, code: str, detail: str, now: float) -> SupervisorDecision:
        """고장을 래치하고 SAFE_STOP 요청 대상 상태로 전환한다."""
        if self.fault is None or self.fault.code != code:
            self.fault = FaultRecord(code, detail, now, now)
        else:
            self.fault.last_time = now
            self.fault.detail = detail
        self.state = SupervisorState.SAFE_STOP_PENDING
        return self.decision(now)

    def confirm_stop(self, now: float) -> SupervisorDecision:
        """A4 게이트가 실제 odom/joint 증거로 STOPPED를 확인했는지 반영한다."""
        if self.fault is None:
            return self.decision(now)
        self.fault.stop_confirmed = self._actuation_valid and self._actuation_stopped
        self.state = SupervisorState.SAFE_STOP if self.fault.stop_confirmed else SupervisorState.SAFE_STOP_PENDING
        return self.decision(now)

    def record_restart(self, component: str) -> bool:
        """남은 재시작 예산이 있을 때만 횟수를 기록한다."""
        key = f"{self.robot_id}:{component}"
        if self.ledger.count(key) >= self.max_restart_attempts:
            if self.fault:
                self.fault.recovery_exhausted = True
            return False
        self.ledger.record(key)
        if self.fault:
            self.fault.recovery_attempts += 1
        return True

    def clear_fault(self, now: float, request_id: str, fault_code: str,
                    root_cause_resolved: bool) -> tuple[bool, str, list[str]]:
        """ClearFault 계약의 조건을 모두 재검증한다.

        accepted=True는 A4 로컬 fault latch 해제 요청이 수락됐다는 뜻뿐이며,
        다른 로봇·D4 SAFE_STOP·B4 차단 조건까지 제거한다는 뜻은 아니다.
        """
        del request_id  # 중복성 검증은 ROS 연결부에서 요청 ID를 기록하며 수행한다.
        del fault_code
        blockers: list[str] = []
        if self.fault is None:
            return False, "CAUSE_ACTIVE", []
        if not self._actuation_valid or not self._actuation_stopped:
            blockers.append("NOT_STOPPED")
        if self.time_verdict.state is not TimeState.RUNNING:
            blockers.append("TIME_INVALID")
        if not root_cause_resolved or not self._safety_valid:
            blockers.append("CAUSE_ACTIVE")
        if self._local_task_active:
            blockers.append("CAUSE_ACTIVE")
        for name, stream in self.streams.items():
            if not stream.fresh(now, self.stream_ttl_s):
                if name.startswith("process:"):
                    blockers.append("FAULT_LOCK")
                else:
                    blockers.append("PEER_STATE_STALE" if name != "actuation_state" else "SENSOR_STALE")
        if "FAULT_LOCK" not in blockers and self.missing_required_components(now):
            blockers.append("FAULT_LOCK")
        if blockers:
            self.state = SupervisorState.FAULT_LATCHED
            return False, blockers[0], blockers
        self.state = SupervisorState.RECOVERY_CHECK
        self.fault = None
        self.state = SupervisorState.CLEAR
        return True, "NONE", []

    def decision(self, now: float) -> SupervisorDecision:
        del now
        reasons = []
        if self.fault:
            reasons.append("FAULT_LOCK")
        if self.time_verdict.state is not TimeState.RUNNING:
            reasons.append("TIME_INVALID")
        if not self._actuation_valid:
            reasons.append("SENSOR_STALE")
        return SupervisorDecision(
            self.state,
            self.fault.code if self.fault else "",
            bool(self.fault and self.fault.stop_confirmed),
            reasons,
            bool(self.fault and self.ledger.count(f"{self.robot_id}:default") < self.max_restart_attempts),
        )
