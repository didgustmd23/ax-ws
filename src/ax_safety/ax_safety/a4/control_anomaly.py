"""A4가 제어 이상 모델 입력으로 받을 ActuationState의 안전한 검증.

Isolation Forest의 학습 데이터·특징 선택·이상 점수 임계값은 아직 팀에서
확정하지 않았다. 따라서 이 파일은 모델을 흉내 내지 않고, 모델에 넘기기
전 반드시 확인해야 하는 계약 입력의 형식과 안전성을 검사한다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any


ACTUATION_SCHEMA_VERSION = 2
ACTUATION_STATES = frozenset(range(0, 6))


@dataclass(frozen=True)
class ControlObservationVerdict:
    """ActuationState 한 건의 입력 검증 결과.

    ``valid``가 참이면 A4가 이 표본을 제어 상태 관측으로 사용할 수
    있다는 뜻이다. 이것은 Isolation Forest가 정상으로 판정했다는 뜻도,
    주행 허가를 의미하지도 않는다. ``reason``은 로그와 기존 A4
    ``SENSOR_INVALID`` fault 상세에 사용하는 설명이다.
    """

    valid: bool
    reason: str


def validate_actuation_observation(
    message: Any,
    expected_robot_id: str,
) -> ControlObservationVerdict:
    """A2/A4 공통 ActuationState 입력을 모델 전 단계에서 검증한다.

    매개변수 ``message``는 ROS ``ActuationState``지만, ROS가 없는 단위
    시험에서도 같은 규칙을 재사용할 수 있도록 속성만 읽는다. 다음을
    차례로 확인한다.

    * Schema 2인지 확인해 Schema 1을 안전한 상태로 오인하지 않는다.
    * 메시지의 robot_id가 현재 A4가 감독하는 로봇과 같은지 확인한다.
    * 생산자가 valid=false로 표시했거나 revision이 0이면 관측을 쓰지 않는다.
    * state가 계약 enum 범위인지 확인한다.
    * 선속도·각속도·최대 관절 속도가 유한하고 음수가 아닌지 확인한다.

    하나라도 실패하면 ``valid=False``를 반환한다. 이때 호출자는 해당
    표본을 정상·정지·모델 입력으로 사용하지 않고 fail-closed 처리한다.
    """

    meta = getattr(message, "meta", None)
    if meta is None:
        return ControlObservationVerdict(False, "ACTUATION_META_MISSING")
    if getattr(meta, "schema_version", 0) != ACTUATION_SCHEMA_VERSION:
        return ControlObservationVerdict(False, "ACTUATION_SCHEMA_INVALID")
    if getattr(message, "robot_id", "") != expected_robot_id:
        return ControlObservationVerdict(False, "ACTUATION_ROBOT_MISMATCH")
    if not bool(getattr(meta, "valid", False)):
        return ControlObservationVerdict(False, "ACTUATION_INVALID")
    if int(getattr(meta, "revision", 0)) <= 0:
        return ControlObservationVerdict(False, "ACTUATION_REVISION_INVALID")
    if int(getattr(message, "state", -1)) not in ACTUATION_STATES:
        return ControlObservationVerdict(False, "ACTUATION_STATE_INVALID")

    for field_name in ("linear_speed", "angular_speed", "max_joint_speed"):
        value = getattr(message, field_name, float("nan"))
        if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            return ControlObservationVerdict(False, f"ACTUATION_{field_name.upper()}_INVALID")
        if float(value) < 0.0:
            return ControlObservationVerdict(False, f"ACTUATION_{field_name.upper()}_NEGATIVE")
    return ControlObservationVerdict(True, "ACTUATION_VALID")
