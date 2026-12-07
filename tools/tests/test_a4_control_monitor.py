"""A4 W6 제어 상태 입력 검증과 필수 노드 heartbeat 감독 시험."""

import sys
from dataclasses import dataclass
from dataclasses import field
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "ax_safety"))

from ax_safety.a4.a4_supervisor_rules import (  # noqa: E402
    ClockVerdict,
    SafetySupervisorRules,
    SupervisorState,
    TimeState,
)
from ax_safety.a4.control_anomaly import validate_actuation_observation  # noqa: E402


@dataclass
class Meta:
    schema_version: int = 2
    valid: bool = True
    revision: int = 1


@dataclass
class Actuation:
    meta: Meta = field(default_factory=Meta)
    robot_id: str = "robot_1"
    state: int = 4
    linear_speed: float = 0.0
    angular_speed: float = 0.0
    max_joint_speed: float = 0.0


def test_actuation_contract_input_is_validated_before_model_use():
    assert validate_actuation_observation(Actuation(), "robot_1").valid

    invalid = Actuation(robot_id="robot_2")
    assert validate_actuation_observation(invalid, "robot_1").reason == "ACTUATION_ROBOT_MISMATCH"

    invalid = Actuation(linear_speed=float("nan"))
    assert validate_actuation_observation(invalid, "robot_1").reason == "ACTUATION_LINEAR_SPEED_INVALID"


def test_schema_revision_and_state_are_fail_closed():
    assert validate_actuation_observation(Actuation(meta=Meta(schema_version=1)), "robot_1").reason == "ACTUATION_SCHEMA_INVALID"
    assert validate_actuation_observation(Actuation(meta=Meta(revision=0)), "robot_1").reason == "ACTUATION_REVISION_INVALID"
    assert validate_actuation_observation(Actuation(state=99), "robot_1").reason == "ACTUATION_STATE_INVALID"


def test_required_heartbeat_is_missing_until_fresh_observation():
    rules = SafetySupervisorRules("robot_1", stream_ttl_s=0.5, required_components=("b4",))
    assert rules.missing_required_components(1.0) == ("b4",)
    rules.update_heartbeat("b4", 1.0)
    assert rules.missing_required_components(1.4) == ()
    assert rules.missing_required_components(1.6) == ("b4",)


def test_required_heartbeat_does_not_create_default_policy():
    rules = SafetySupervisorRules("robot_1")
    rules.update_clock(ClockVerdict(TimeState.RUNNING, 1.0, "CLOCK_RUNNING"))
    assert rules.state is SupervisorState.CLEAR
    assert rules.required_components == ()
