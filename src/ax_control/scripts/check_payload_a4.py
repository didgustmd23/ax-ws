#!/usr/bin/env python3
"""A2 개발용 팔 하중 유지 시험(A4 게이트 경유). 흡착으로 붙인 상자를 하중으로 쓴다.

[개발 우회 — 결과를 운영·안전 승인 근거로 쓰지 않는다]
- A4 플래그 3개: enable_simulation_drive·enable_simulation_arm·arm_operation_verified를 true로 띄운 A4에서만 동작한다.
  (현재 safety_gate의 arm_allowed는 enable_simulation_drive도 요구한다.)
- A4 팔 한계 파일: 검증된 A4 한계가 아니다. 시험자가 /tmp에 만든 개발용 파일이며 해시를 결과에 남긴다(--arm-limits-file).
- A3: 단독 lease_check(policy dev_allow). 허용 응답은 DEV_POLICY_ALLOW로 운영 A3 판정이 아니다.
- 권한: 팔·공구 모두 AUTH_C_MANIPULATION과 실행마다 새로 만든 가짜 goal_id(C4 Goal 없음), lease_generation 1.
- B4: b4_risk_node를 띄우지 않고 이 도구가 SafetyState 대역(schema 1)을 발행한다. 실제 B1~B3 관측이 아니다.
- 부착은 고정 관절이다. 상자가 떨어지지 않은 것은 흡착력 검증이 아니다. 물리 설정(effort 등)은 잠정값이다.

시나리오(하중 단계마다, --repeats 회)
- H 유지: 보호 팔 Action으로 자세 이동 → Action 성공(A4 정지 확인 포함) 직후 --hold 초 기록
- C 취소 정지: 보호 팔 이동 중 Action 취소 → Gazebo 정지 시각부터 --hold 초 기록
- P 보호 정지: 보호 팔 이동 중 SafetyState 대역을 STOP_REQUIRED로 → SAFETY_STOP 종료 → 같은 방식 기록 → CLEAR 복구

관측: joint_states ↔ Gazebo 링크 재계산 관절각, attach_state ↔ Gazebo 상자 자세(TCP 기준),
A4 actuation_state(STOPPED·arm_allowed·block_reasons), Gazebo 차체 자세 ↔ odom.
판정: --criteria(기본 config/payload_hold_criteria_dev.yaml)의 A2-H1~H3만 PASS/FAIL, H4~H7은 recorded.

실행 순서(같은 ROS_DOMAIN_ID·GZ_PARTITION·ROS_AUTOMATIC_DISCOVERY_RANGE)
  1) ros2 launch ax_control simulation.launch.py robot_ids:=robot_1 gui:=false       (safety:=false, B4 없음)
  2) a4_safety_gate·a4_protected_arm_server를 /ax/robot_1 namespace에서 ros2 run(위 플래그·한계 파일)
  3) ros2 run ax_task_executor lease_check (robot_id robot_1, policy dev_allow)
  4) python3 src/ax_control/scripts/check_payload_a4.py --robot-id robot_1 --arm-limits-file <파일>
자세한 명령은 src/ax_control/README.md '개발 시험' 절. 사전 조건이 맞지 않으면 우회하지 않고 aborted로 기록한다.
"""

import argparse
from collections import deque
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import sys
import threading
import time
import uuid
from zoneinfo import ZoneInfo

import numpy as np
import yaml

WORKSPACE = Path(__file__).resolve().parents[3]
DEFAULT_CRITERIA = Path(__file__).resolve().parents[1] / "config/payload_hold_criteria_dev.yaml"

# 이 도구가 발행하는 SafetyState 대역의 출처 이름. 결과·로그에서 실제 B4와 구분한다.
SAFETY_DOUBLE_SOURCE = "a2_payload_test_safety_double"
# SafetyState 대역의 CLEAR 속도 상한(m/s, rad/s). safety_limits.yaml 개발 상한과 같다(팔 시험이라 주행에는 쓰지 않음).
SAFETY_DOUBLE_MAX_LINEAR = 0.67
SAFETY_DOUBLE_MAX_ANGULAR = 0.50

# C·P 시나리오: 시작 자세에서 목표 자세로 가는 도중(sim s) 취소·보호 정지를 건다.
STOP_FROM_POSE = "neutral"
STOP_TO_POSE = "reach_max"
STOP_TRIGGER_AFTER_SECONDS = 1.5
# 정지 뒤 Gazebo 정지 시각을 찾을 때까지 기다리는 sim 시간 상한(s)
STOP_SEARCH_SECONDS = 5.0

# 보호 팔 결과 코드. A4는 fail-closed 정지를 "SAFETY_STOP:<사유>"로 보낸다(protected_arm_server.cpp).
# P가 SafetyState STOP_REQUIRED를 걸면 사유는 SAFETY_LEVEL_STOP_REQUIRED다. ""는 사유 없는 이전 형식이다
SAFETY_STOP_CODE = "SAFETY_STOP"
P_EXPECTED_SAFETY_STOP_REASONS = ("", "SAFETY_LEVEL_STOP_REQUIRED")
# action_msgs/GoalStatus.STATUS_ABORTED 값(순수 함수에서 ROS 없이 쓰려고 둔다)
GOAL_STATUS_ABORTED = 6

# A4 상태 기다림(벽시계 s). 사전 조건과 P 복구 뒤 arm_allowed 재확인에 쓴다.
ARM_ALLOWED_WAIT_SECONDS = 20.0

# 판정 결과 값
PASS, FAIL, NOT_JUDGED, RECORDED, NOT_APPLICABLE = "PASS", "FAIL", "not_judged", "recorded", "not_applicable"

# 기준 파일에 반드시 있어야 하는 키
CRITERIA_KEYS = ("conditions", "max_hold_joint_deviation_rad", "attach", "max_failed_runs", "record_only")


# 기준 파일을 읽어 필요한 키와 값 범위를 확인한다
def load_criteria(path):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))

    if not isinstance(data, dict):
        raise ValueError(f"{path}: 사전 형식이 아님")

    missing = [key for key in CRITERIA_KEYS if key not in data]

    if missing:
        raise ValueError(f"{path}: 키 없음 {missing}")

    deviation = float(data["max_hold_joint_deviation_rad"])
    slip = float(data["attach"]["max_box_slip_in_tcp_m"])

    if not (0.0 < deviation < 1.0 and 0.0 < slip < 1.0):
        raise ValueError(f"{path}: 처짐·미끄러짐 상한 범위 밖")

    conditions = data["conditions"]

    for key in ("masses_kg", "poses", "repeats", "hold_seconds"):
        if key not in conditions:
            raise ValueError(f"{path}: conditions.{key} 없음")

    return data


# 실행 인자가 기준 파일의 시험 조건과 다른 항목 목록을 돌려준다(빈 목록이면 같음)
def condition_mismatch(masses, poses, repeats, hold_seconds, criteria):
    conditions = criteria["conditions"]
    mismatch = []

    if [float(mass) for mass in masses] != [float(mass) for mass in conditions["masses_kg"]]:
        mismatch.append("masses_kg")

    if list(poses) != list(conditions["poses"]):
        mismatch.append("poses")

    if int(repeats) != int(conditions["repeats"]):
        mismatch.append("repeats")

    if not math.isclose(float(hold_seconds), float(conditions["hold_seconds"])):
        mismatch.append("hold_seconds")

    return mismatch


# 실행마다 고정하는 가짜 C 권한 필드를 만든다. goal_id는 소문자 16진수 32자(계약 형식)다
def make_authority(run_tag):
    return {
        "goal_id": uuid.uuid4().hex,
        "execution_id": f"a2_payload_a4_{run_tag}",
        "lease_generation": 1,
    }


# 보호 팔 결과 error_code에서 SAFETY_STOP 사유를 분리한다.
# A4(PR #129)는 "SAFETY_STOP:<사유>"를 보내고, 이전 형식은 사유 없는 "SAFETY_STOP"이다. SAFETY_STOP이 아니면 None
def safety_stop_reason(error_code):
    code = str(error_code or "")

    if code == SAFETY_STOP_CODE:
        return ""

    if code.startswith(SAFETY_STOP_CODE + ":"):
        return code[len(SAFETY_STOP_CODE) + 1:]

    return None


# P 시나리오의 Action 결과가 시험이 건 정지(SafetyState STOP_REQUIRED)와 맞는지 판정한다.
# ABORTED이고 사유 없는 이전 형식 또는 STOP_REQUIRED 사유일 때만 참이다.
# 다른 사유(SAFETY_STAMP_FUTURE·ARM_NOT_ALLOWED 등)의 중단은 시나리오 정지로 세지 않는다
def p_result_as_expected(goal_status, error_code):
    if int(goal_status) != GOAL_STATUS_ABORTED:
        return False

    return safety_stop_reason(error_code) in P_EXPECTED_SAFETY_STOP_REASONS


# 이동 목표 관절각을 알려진 자세 이름으로 바꾼다(없으면 None). poses는 {이름: 관절각 목록}
def pose_name_of(target, poses, tolerance=1e-6):
    for name, values in poses.items():
        if len(values) == len(target) and all(abs(a - b) <= tolerance for a, b in zip(values, target)):
            return name

    return None


# 위치 표본 목록과 기준 관절각 사이의 최대 |차이|(rad). 표본이 없으면 inf
def max_deviation(samples, reference):
    values = [
        abs(position - goal)
        for sample in samples
        for position, goal in zip(sample, reference)
    ]

    return max(values, default=math.inf)


# 4×4 자세 목록에서 첫 자세 대비 최대 수평·수직 이동(m)과 최대 yaw 변화(rad)
def pose_drift(matrices):
    if not matrices:
        return {"translation_m": None, "yaw_rad": None}

    anchor = matrices[0]
    anchor_yaw = math.atan2(float(anchor[1, 0]), float(anchor[0, 0]))

    translation = max(float(np.linalg.norm(item[:3, 3] - anchor[:3, 3])) for item in matrices)
    yaw = max(
        abs(math.remainder(math.atan2(float(item[1, 0]), float(item[0, 0])) - anchor_yaw, math.tau))
        for item in matrices
    )

    return {"translation_m": translation, "yaw_rad": yaw}


# (x, y, yaw) 목록에서 첫 값 대비 최대 이동(m)과 yaw 변화(rad). odom 비교용
def planar_drift(samples):
    if not samples:
        return {"translation_m": None, "yaw_rad": None}

    x0, y0, yaw0 = samples[0]

    return {
        "translation_m": max(math.hypot(x - x0, y - y0) for x, y, _ in samples),
        "yaw_rad": max(abs(math.remainder(yaw - yaw0, math.tau)) for _, _, yaw in samples),
    }


# A4 actuation_state 기록에서 구간 [start, end]의 STOPPED·허가 요약을 만든다
def summarize_actuation(samples, start, end, reference_time=None):
    window = [item for item in samples if start <= item["stamp"] <= end]
    stopped = [item for item in window if item["state"] == "STOPPED"]
    reasons = sorted({reason for item in window for reason in item["block_reasons"]})

    first_stopped = None

    if reference_time is not None:
        later = [item["stamp"] for item in samples if item["stamp"] >= reference_time and item["state"] == "STOPPED"]
        first_stopped = (min(later) - reference_time) if later else None

    return {
        "samples": len(window),
        "stopped_fraction": (len(stopped) / len(window)) if window else None,
        "non_stopped_samples": len(window) - len(stopped),
        "states": sorted({item["state"] for item in window}),
        "arm_allowed_fraction": (sum(1 for item in window if item["arm_allowed"]) / len(window)) if window else None,
        "invalid_samples": sum(1 for item in window if not item["valid"]),
        "block_reasons": reasons,
        "first_stopped_after_reference_s": first_stopped,
    }


# 실행 한 건(case)의 기준 판정 항목을 만든다. 측정이 없으면 FAIL(자료 없음)로 남긴다
def judge_case(case, criteria):
    items = []
    limit = float(criteria["max_hold_joint_deviation_rad"])
    slip_limit = float(criteria["attach"]["max_box_slip_in_tcp_m"])

    # 구조: Action 결과가 시나리오 기대값과 같아야 한다(H 성공, C 취소, P SAFETY_STOP)
    items.append({
        "id": "STRUCT-ACTION",
        "result": PASS if case.get("action_as_expected") else FAIL,
        "detail": f"기대 {case.get('expected_action')}, 실제 {case.get('action')}",
    })

    # 구조: 두 관측 일치(개발용 구조 판정, check_payload_tracking과 같은 값)
    agreement = case.get("max_joint_states_vs_gazebo_rad")
    items.append({
        "id": "STRUCT-AGREEMENT",
        "result": PASS if agreement is not None and agreement <= case.get("agreement_tolerance_rad", 1e-3) else FAIL,
        "detail": f"joint_states↔Gazebo {agreement}",
    })

    # A2-H1: 두 경로 각각 처짐 ≤ limit
    reported = case.get("deviation_joint_states_rad")
    observed = case.get("deviation_gazebo_rad")
    ok = reported is not None and observed is not None and reported <= limit and observed <= limit
    items.append({
        "id": "A2-H1",
        "result": PASS if ok else FAIL,
        "detail": f"joint_states {reported}, Gazebo {observed}, 상한 {limit} rad",
    })

    # A2-H2: 하중이 있으면 attach_state와 Gazebo 상자 위치 모두
    if case.get("box_mass_kg", 0.0) > 0.0:
        signal = case.get("attach_signal_all")
        slip = case.get("box_slip_in_tcp_m")
        ok = bool(signal) and slip is not None and slip <= slip_limit
        items.append({
            "id": "A2-H2",
            "result": PASS if ok else FAIL,
            "detail": f"attach_state 전 구간 {signal}, TCP 기준 상자 이동 {slip} m(상한 {slip_limit})",
        })
    else:
        items.append({"id": "A2-H2", "result": NOT_APPLICABLE, "detail": "하중 없음"})

    for record_id in criteria["record_only"]:
        items.append({"id": str(record_id), "result": RECORDED, "detail": "값만 기록(판정 안 함)"})

    return items


# 실행 한 건이 실패인지(FAIL 항목이 하나라도 있거나 측정 중단) 돌려준다
def case_failed(case):
    return bool(case.get("aborted")) or any(item["result"] == FAIL for item in case.get("judgment", []))


# 하중 단계 한 개의 시나리오별 A2-H3(반복 수·실패 0)을 판정한다
def judge_stage(cases, scenarios, repeats, poses, criteria):
    allowed = int(criteria["max_failed_runs"])
    groups = []

    for scenario in scenarios:
        keys = [(scenario, pose) for pose in poses] if scenario == "H" else [(scenario, None)]

        for key in keys:
            runs = [case for case in cases if case["scenario"] == key[0] and case.get("pose") == key[1]]
            failed = [case["label"] for case in runs if case_failed(case)]
            complete = len(runs) == repeats
            ok = complete and len(failed) <= allowed

            groups.append({
                "id": "A2-H3",
                "scenario": key[0],
                "pose": key[1],
                "runs": len(runs),
                "required_runs": repeats,
                "failed": failed,
                "result": PASS if ok else FAIL,
            })

    return groups


# numpy 값을 JSON으로 바꿀 수 있게 변환한다
def to_json(value):
    if isinstance(value, dict):
        return {str(key): to_json(item) for key, item in value.items()}

    if isinstance(value, (list, tuple, set)):
        return [to_json(item) for item in value]

    if isinstance(value, np.ndarray):
        return to_json(value.tolist())

    if isinstance(value, (np.floating, float)):
        return None if not math.isfinite(float(value)) else float(value)

    if isinstance(value, np.integer):
        return int(value)

    return value


# 파일 SHA-256(16진수). 없으면 None
def file_sha256(path):
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except OSError:
        return None


# 명령행 인자를 정의한다(ROS 없이 시험할 수 있게 분리)
def build_parser():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot-id", default="robot_1")
    parser.add_argument("--masses", type=float, nargs="+", default=[0.0, 0.5, 1.0, 2.0], help="단계 질량(kg)")
    parser.add_argument("--poses", nargs="+", default=["reach_left", "reach_right", "reach_max"])
    parser.add_argument("--scenarios", nargs="+", default=["H", "C", "P"], choices=["H", "C", "P"])
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--hold", type=float, default=5.0, help="유지 기록 구간(sim s)")
    parser.add_argument("--criteria", type=Path, default=DEFAULT_CRITERIA)
    parser.add_argument("--arm-limits-file", type=Path, required=True,
                        help="A4 보호 팔 서버에 준 개발용 팔 한계 파일(해시 기록용, 검증된 한계 아님)")
    parser.add_argument("--output", type=Path, default=None, help="결과 폴더(기본 log/a2_payload_a4/<KST 시각>)")
    parser.add_argument("--safety-stamp-margin", type=float, default=0.0,
                        help="SafetyState 대역 stamp를 이만큼(s) 과거로 둔다(0~0.3, 기본 0). 결과 bypasses에 남는다")

    return parser


# 인자 값의 범위를 확인한다. 문제가 있으면 메시지 목록을 돌려준다
def validate_arguments(arguments, pose_names, max_mass):
    problems = []

    if any(not 0.0 <= mass <= max_mass for mass in arguments.masses):
        problems.append(f"--masses는 0 이상 {max_mass} kg 이하")

    unknown = [pose for pose in arguments.poses if pose not in pose_names]

    if unknown:
        problems.append(f"알 수 없는 자세 {unknown}")

    if arguments.repeats < 1 or arguments.hold <= 0:
        problems.append("--repeats는 1 이상, --hold는 양수")

    if not 0.0 <= arguments.safety_stamp_margin <= 0.3:
        problems.append("--safety-stamp-margin은 0 이상 0.3 이하")

    if not arguments.arm_limits_file.is_file():
        problems.append(f"--arm-limits-file 없음: {arguments.arm_limits_file}")

    return problems


# ---- 아래는 ROS·Gazebo 실행부. 위 함수는 ROS 없이 단위 시험한다 ----


# ROS 실행부를 만든다. 모듈을 읽기만 하는 단위 시험이 rclpy 초기화 없이 위 함수를 쓰도록 함수 안에서 import한다
def build_runtime():
    import rclpy
    from action_msgs.msg import GoalStatus
    from ax_interfaces.action import ProtectedArmTrajectory
    from ax_interfaces.msg import ActuationState, SafetyState
    from ax_interfaces.srv import CheckCommandLease, ToolCommand
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from trajectory_msgs.msg import JointTrajectoryPoint

    import check_payload_tracking as tracking
    from check_stop_feedback import STOP_ARM_RAD_S, STOP_HOLD_SECONDS
    from check_tool_attach import ARM_JOINTS
    from gazebo_observer import first_stable_below, in_tcp_frame, joint_speed_series, nearest_pairs, tilt_angle

    state_names = {
        ActuationState.UNKNOWN: "UNKNOWN",
        ActuationState.RUNNING: "RUNNING",
        ActuationState.STOP_REQUESTED: "STOP_REQUESTED",
        ActuationState.STOPPING: "STOPPING",
        ActuationState.STOPPED: "STOPPED",
        ActuationState.FAULT: "FAULT",
    }

    state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    # 실제 A3·A4와 함께 쓰는 하중 시험 노드. 모의 상대와 제어기 직접 Action은 만들지 않는다
    class A4PayloadTester(tracking.PayloadTester):
        MOCK_COUNTERPARTS = False

        # 보호 팔 Action, A4·공구·odom 기록, SafetyState 대역을 준비한다
        def __init__(self, robot_id, limits, authority, stamp_margin_s=0.0):
            super().__init__(robot_id, limits)

            self.stamp_margin_s = float(stamp_margin_s)

            self.authority = authority
            self.history_lock = threading.Lock()
            self.actuation_history = deque(maxlen=20000)
            self.attach_history = deque(maxlen=20000)
            self.odom_history = deque(maxlen=20000)
            self.last_result = {}
            # 이동 단계마다 보호 팔 결과를 남기는 기록(run_stage가 단계마다 비우고 결과 JSON "moves"로 쓴다)
            self.move_phase = ""
            self.move_log = []

            self.protected_client = ActionClient(
                self,
                ProtectedArmTrajectory,
                f"{self.namespace}/arm/execute_trajectory",
            )
            self.lease_probe = self.create_client(
                CheckCommandLease,
                f"{self.namespace}/executor/lease/check_command",
            )

            self.create_subscription(
                ActuationState,
                f"{self.namespace}/safety/actuation_state",
                self.on_actuation,
                state_qos,
            )
            self.create_subscription(
                Odometry,
                f"{self.namespace}/diff_drive_controller/odom",
                self.on_odom,
                20,
            )

            # SafetyState 대역(B4 대신). level은 P 시나리오가 바꾼다
            self.safety_level = SafetyState.CLEAR
            self.safety_session = uuid.uuid4().hex
            self.safety_revision = 0
            self.safety_topic = f"{self.namespace}/safety/state"
            self.safety_publisher = self.create_publisher(SafetyState, self.safety_topic, state_qos)

            # executor 부하(/clock 1 kHz 등)와 무관하게 벽시계 0.05 s마다 발행한다. 발행 간격 최대값을 기록한다
            self.safety_publish_times = deque(maxlen=200000)
            self.safety_stamp_lags = deque(maxlen=200000)
            self.actuation_receive_times = deque(maxlen=200000)
            self.safety_stop_event = threading.Event()
            self.safety_thread = threading.Thread(target=self.safety_loop, daemon=True)
            self.safety_thread.start()

        # SafetyState 대역 발행 스레드. stop_safety()로 끝낸다
        def safety_loop(self):
            while not self.safety_stop_event.wait(0.05):
                try:
                    self.publish_safety()
                except Exception as error:  # 종료 중 발행 실패는 기록만 하고 멈춘다
                    print(f"[INFO] SafetyState 대역 발행 중단: {error}", flush=True)
                    return

        # 발행 스레드를 멈춘다
        def stop_safety(self):
            self.safety_stop_event.set()
            self.safety_thread.join(timeout=2.0)

        # SafetyState 대역 발행 간격(벽시계 s) 요약
        def safety_publish_gaps(self):
            times = list(self.safety_publish_times)
            gaps = [later - earlier for earlier, later in zip(times, times[1:])]
            lags = list(self.safety_stamp_lags)
            received = list(self.actuation_receive_times)
            receive_gaps = [later - earlier for earlier, later in zip(received, received[1:])]

            return {
                "count": len(times),
                "max_gap_s": max(gaps, default=None),
                "gaps_over_0_25_s": sum(1 for gap in gaps if gap > 0.25),
                "stamp_lag_behind_gazebo_s": {
                    "max": max(lags, default=None),
                    "over_0_3_s": sum(1 for lag in lags if lag > 0.3),
                    "over_0_5_s": sum(1 for lag in lags if lag > 0.5),
                },
                "actuation_receive_wall_gap_s": {
                    "max": max(receive_gaps, default=None),
                    "over_0_3_s": sum(1 for gap in receive_gaps if gap > 0.3),
                },
            }

        # SafetyState 대역을 발행한다. CLEAR면 모든 방향 허용, 그 밖에는 정지 권고다
        def publish_safety(self):
            now = self.get_clock().now()

            if now.nanoseconds == 0:
                return

            clear = self.safety_level == SafetyState.CLEAR
            self.safety_revision += 1

            message = SafetyState()
            # stamp_margin_s만큼 과거 stamp(대역 B4의 고정 지연). 소비자 /clock이 조금 늦어 미래 stamp로 거절되는 것을 피한다
            message.meta.header.stamp = (now - Duration(seconds=self.stamp_margin_s)).to_msg()
            message.meta.schema_version = 1
            message.meta.source_id = SAFETY_DOUBLE_SOURCE
            message.meta.source_session_id = self.safety_session
            message.meta.revision = self.safety_revision
            message.meta.valid = True
            message.robot_id = self.robot_id
            message.level = self.safety_level
            message.reason_code = "" if clear else "TEST_DOUBLE_STOP"
            message.sensor_valid = True
            message.front_sensor_valid = True
            message.rear_sensor_valid = True
            message.localization_valid = True
            message.allow_forward = clear
            message.allow_backward = clear
            message.allow_rotate = clear
            message.max_linear_speed = SAFETY_DOUBLE_MAX_LINEAR if clear else 0.0
            message.max_angular_speed = SAFETY_DOUBLE_MAX_ANGULAR if clear else 0.0

            self.safety_publisher.publish(message)
            self.safety_publish_times.append(time.monotonic())

            # 진단: 이 노드 sim 시각(/clock 처리)이 Gazebo 자세 stamp보다 얼마나 늦은지(s)
            gazebo_stamp = self.observer.latest_stamp if self.observer is not None else None

            if gazebo_stamp is not None:
                self.safety_stamp_lags.append(gazebo_stamp - now.nanoseconds * 1e-9)

        # A4 actuation_state를 sim 시각과 함께 저장한다
        def on_actuation(self, message):
            stamp = message.meta.header.stamp.sec + message.meta.header.stamp.nanosec * 1e-9
            self.actuation_receive_times.append(time.monotonic())

            with self.history_lock:
                self.actuation_history.append({
                    "stamp": stamp,
                    "state": state_names.get(message.state, str(message.state)),
                    "arm_allowed": bool(message.arm_allowed),
                    "drive_allowed": bool(message.drive_allowed),
                    "valid": bool(message.meta.valid),
                    "source_id": message.meta.source_id,
                    "block_reasons": list(message.block_reasons),
                    "max_joint_speed": float(message.max_joint_speed),
                })

        # attach_state를 최신값과 함께 sim 수신 시각으로 기록한다
        def on_attach_state(self, message):
            super().on_attach_state(message)

            with self.history_lock:
                self.attach_history.append({
                    "stamp": self.sim_now(),
                    "attached": bool(message.attached),
                    "object_id": message.object_id,
                    "valid": bool(message.meta.valid),
                })

        # odom 자세(x, y, yaw)를 stamp와 함께 기록한다
        def on_odom(self, message):
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            orientation = message.pose.pose.orientation
            yaw = math.atan2(
                2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
            )

            with self.history_lock:
                self.odom_history.append((stamp, message.pose.pose.position.x, message.pose.pose.position.y, yaw))

        # 구간 [start, end]의 기록을 복사해 돌려준다
        def actuation_between(self, start, end=math.inf):
            with self.history_lock:
                return [item for item in self.actuation_history if start <= item["stamp"] <= end]

        # 구간의 attach_state 기록
        def attach_between(self, start, end):
            with self.history_lock:
                return [item for item in self.attach_history if start <= item["stamp"] <= end]

        # 구간의 odom (x, y, yaw) 목록
        def odom_between(self, start, end):
            with self.history_lock:
                return [(x, y, yaw) for stamp, x, y, yaw in self.odom_history if start <= stamp <= end]

        # 가장 최근 A4 상태. 없으면 None
        def latest_actuation(self):
            with self.history_lock:
                return self.actuation_history[-1] if self.actuation_history else None

        # A4 arm_allowed가 참이고 meta가 유효해질 때까지 벽시계 상한 안에서 기다린다
        def wait_arm_allowed(self, wall_limit_seconds=ARM_ALLOWED_WAIT_SECONDS):
            deadline = time.monotonic() + wall_limit_seconds

            while time.monotonic() < deadline:
                latest = self.latest_actuation()

                if latest is not None and latest["valid"] and latest["arm_allowed"]:
                    return True

                time.sleep(0.05)

            return False

        # 공구 명령을 이 실행의 가짜 C 권한으로 보낸다
        def send_tool(self, command, object_id, request_id=None, generation=None):
            request = ToolCommand.Request()
            request.request_id = request_id or uuid.uuid4().hex
            request.robot_id = self.robot_id
            request.execution_id = self.authority["execution_id"]
            request.goal_id = self.authority["goal_id"]
            request.object_id = object_id
            request.lease_generation = generation or self.authority["lease_generation"]
            request.command = command

            done = threading.Event()
            future = self.tool_client.call_async(request)
            future.add_done_callback(lambda _: done.set())

            if not done.wait(5.0):
                raise RuntimeError("tool_command 응답 없음")

            response = future.result()

            if not response.accepted:
                print(f"[INFO] 공구 명령 거절: {response.reason_code}", flush=True)

            return response

        # 보호 팔 Action 목표를 보내고 수락된 handle을 돌려준다. A4가 거절하면 예외
        def send_goal(self, target, seconds):
            point = JointTrajectoryPoint()
            point.positions = [float(value) for value in target]
            point.velocities = [0.0] * len(target)
            point.time_from_start = Duration(seconds=seconds).to_msg()

            goal = ProtectedArmTrajectory.Goal()
            goal.request_id = uuid.uuid4().hex
            goal.authority = ProtectedArmTrajectory.Goal.AUTH_C_MANIPULATION
            goal.execution_id = self.authority["execution_id"]
            goal.goal_id = self.authority["goal_id"]
            goal.lease_generation = self.authority["lease_generation"]
            goal.trajectory.joint_names = list(ARM_JOINTS)
            goal.trajectory.points = [point]

            done = threading.Event()
            future = self.protected_client.send_goal_async(goal)
            future.add_done_callback(lambda _: done.set())

            if not done.wait(10.0):
                raise RuntimeError("보호 팔 Action 응답 없음")

            if not future.result().accepted:
                latest = self.latest_actuation()
                reasons = latest["block_reasons"] if latest else "A4 상태 없음"
                raise RuntimeError(f"보호 팔 목표 거절(A4). arm_allowed 최신 {latest and latest['arm_allowed']}, 사유 {reasons}")

            return future.result()

        # 보호 팔 결과를 last_result에 기록하고 (GoalStatus, 0|1)을 돌려준다. 1은 SUCCEEDED가 아님
        def record_result(self, response):
            status = response.result.status

            self.last_result = {
                "goal_status": int(response.status),
                "outcome": int(status.outcome),
                "error_code": status.error_code,
                "safety_stop_reason": safety_stop_reason(status.error_code) or "",
                "detail": status.detail,
                "block_reasons": list(response.result.block_reasons),
            }

            succeeded = status.outcome == status.SUCCEEDED

            # 실패하면 직전 3 s(sim)의 A4 상태를 원인 확인용으로 붙인다
            if not succeeded:
                now = self.sim_now()
                self.last_result["a4_recent"] = [
                    [item["stamp"], item["state"], item["arm_allowed"], item["valid"], item["block_reasons"]]
                    for item in self.actuation_between(now - 3.0)
                ]

            return response.status, 0 if succeeded else 1

        # 보호 팔로 목표 자세까지 움직인다. 결과는 last_result에도 남는다
        def move(self, target):
            seconds = self.trajectory_seconds(self.current_positions(), target)
            handle = self.send_goal(target, seconds)
            response = self.wait_future(handle.get_result_async(), 60.0 + 10.0 * seconds)
            result = self.record_result(response)

            # 이동 단계·목표 자세와 결과 코드를 남긴다(집기·들어 올림·해제는 tracking 함수가 이 move를 부른다)
            known = dict(tracking.POSES, pick=tracking.PICK_POSE, lift=tracking.LIFT_POSE)
            self.move_log.append({
                "phase": self.move_phase,
                "pose": pose_name_of(list(target), known),
                "end_sim": self.sim_now(),
                "goal_status": self.last_result["goal_status"],
                "error_code": self.last_result["error_code"],
                "safety_stop_reason": self.last_result["safety_stop_reason"],
                "detail": self.last_result["detail"],
            })

            return result

    # 유지 구간 관측을 모아 case 사전에 채운다. reference는 처짐 기준 관절각(rad)이며
    # reference_gazebo를 주면 Gazebo 경로는 그 값과 비교한다(C·P: 경로별 정지 시각 관절각)
    def measure_window(node, case, start, end, reference, box_name, box_reference, reference_gazebo=None):
        node.wait_records(end)

        joint_samples = node.joint_samples(start, end)
        gazebo_samples = [item for item in node.observer.since(start) if item["stamp"] <= end]

        case["window_s"] = [start, end]
        case["samples"] = {"joint_states": len(joint_samples), "gazebo": len(gazebo_samples)}

        if not joint_samples or not gazebo_samples:
            case["aborted"] = "유지 구간 표본 없음"
            return

        case["deviation_joint_states_rad"] = max_deviation([sample["position"] for sample in joint_samples], reference)
        case["deviation_gazebo_rad"] = max_deviation(
            [[item["joints"][joint] for joint in ARM_JOINTS] for item in gazebo_samples],
            reference if reference_gazebo is None else reference_gazebo,
        )

        pairs = nearest_pairs(
            [(sample["stamp"], sample["position"]) for sample in joint_samples],
            [(item["stamp"], item["joints"]) for item in gazebo_samples],
            tracking.PAIR_MAX_GAP_SECONDS,
        )
        case["max_joint_states_vs_gazebo_rad"] = max(
            (abs(position - observed[joint]) for reported, observed in pairs for position, joint in zip(reported, ARM_JOINTS)),
            default=None,
        )
        case["agreement_tolerance_rad"] = tracking.AGREEMENT_TOLERANCE_RAD
        case["max_reconstruction_residual_rad"] = max(item["residual"] for item in gazebo_samples)
        case["max_joint_speed_joint_states_rad_s"] = max(
            abs(value) for sample in joint_samples for value in sample["velocity"]
        )

        # A2-H4 effort
        limits = node.observer.effort_limits()
        effort = {
            joint: max(abs(sample["effort"][index]) for sample in joint_samples)
            for index, joint in enumerate(ARM_JOINTS)
        }
        case["max_effort_nm"] = effort
        case["effort_ratio"] = {joint: effort[joint] / limits[joint] for joint in ARM_JOINTS if limits[joint]}

        # A2-H5 TCP·상자 세계 좌표 이동
        case["tcp_world_drift"] = pose_drift([item["tcp_world"] for item in gazebo_samples])

        # A2-H6 차체 실제 이동(Gazebo)과 odom 이동
        case["base_gazebo_drift"] = pose_drift([item["base_world"] for item in gazebo_samples])
        case["base_odom_drift"] = planar_drift(node.odom_between(start, end))
        case["max_base_tilt_rad"] = max(tilt_angle(item["base_world"]) for item in gazebo_samples)

        # A2-H7 A4 상태. 원자료(stamp, 상태, arm_allowed, 팔 최대 속도)도 남긴다
        a4_samples = node.actuation_between(start - 10.0, end + 0.5)
        case["a4"] = summarize_actuation(a4_samples, start, end, case.get("a4_reference_time"))
        case["a4_samples"] = [
            [item["stamp"], item["state"], item["arm_allowed"], item["max_joint_speed"]]
            for item in a4_samples
            if start - 1.0 <= item["stamp"] <= end
        ]

        # A2-H2 부착
        if box_name:
            boxes = [item["models"][box_name] for item in gazebo_samples if box_name in item["models"]]
            slips = [
                float(np.linalg.norm(in_tcp_frame(item["tcp_world"], item["models"][box_name])[:3, 3] - box_reference))
                for item in gazebo_samples
                if box_name in item["models"]
            ]
            attach = node.attach_between(start, end)
            latest = node.attach_state

            # 구간 안에 새 attach_state가 없으면 최신값(이전 수신)이 그 구간의 상태다.
            signals = [item["attached"] and item["object_id"] == box_name for item in attach]
            if latest is not None:
                signals.append(bool(latest.attached) and latest.object_id == box_name)

            case["box_samples"] = len(boxes)
            case["box_slip_in_tcp_m"] = max(slips, default=None)
            case["box_world_drift"] = pose_drift(boxes)
            case["box_min_height_m"] = min((float(item[2, 3]) for item in boxes), default=None)
            case["attach_signal_all"] = bool(signals) and all(signals) and len(boxes) == len(gazebo_samples)

    # H: 자세 이동 → Action 성공 직후 hold 초 기록
    def hold_run(node, mass, pose, repeat, hold_seconds, box_name, box_reference):
        target = tracking.POSES[pose]
        case = {
            "scenario": "H",
            "pose": pose,
            "label": f"H/{pose}/{repeat}",
            "box_mass_kg": mass,
            "target_rad": target,
            "expected_action": "SUCCEEDED",
        }

        status, error = node.move(target)
        start = node.sim_now()
        case["action"] = node.last_result
        case["action_as_expected"] = status == GoalStatus.STATUS_SUCCEEDED and error == 0
        case["a4_reference_time"] = start

        node.wait_sim_guarded(hold_seconds)
        measure_window(node, case, start, start + hold_seconds, target, box_name, box_reference)

        return case

    # C·P: 이동 도중 취소 또는 SafetyState 정지 → Gazebo 정지 시각부터 hold 초 기록
    def stop_run(node, kind, mass, repeat, hold_seconds, box_name, box_reference):
        case = {
            "scenario": kind,
            "pose": None,
            "label": f"{kind}/{repeat}",
            "box_mass_kg": mass,
            "path": [STOP_FROM_POSE, STOP_TO_POSE],
            "expected_action": "CANCELED" if kind == "C" else "ABORTED SAFETY_STOP",
        }

        status, error = node.move(tracking.POSES[STOP_FROM_POSE])

        if status != GoalStatus.STATUS_SUCCEEDED or error:
            case["aborted"] = f"시작 자세 실패 {node.last_result}"
            case["action"] = node.last_result
            return case

        target = tracking.POSES[STOP_TO_POSE]
        seconds = node.trajectory_seconds(node.current_positions(), target)
        handle = node.send_goal(target, seconds)
        result_future = handle.get_result_async()
        node.wait_sim_guarded(STOP_TRIGGER_AFTER_SECONDS)

        trigger = node.sim_now()
        case["trigger_time"] = trigger

        # 걸기 전에 이미 끝났거나(다른 이유의 중단) 팔이 움직이지 않으면 이 시나리오의 정지로 보지 않는다
        case["finished_before_trigger"] = result_future.done()
        recent = node.observer.since(trigger - 0.3)
        speeds = joint_speed_series(
            [(item["stamp"], item["joints"]) for item in recent],
            tracking.GAZEBO_SPEED_WINDOW_SECONDS,
        )
        case["gazebo_speed_at_trigger_rad_s"] = max((speed for _, speed in speeds), default=None)
        moving = case["gazebo_speed_at_trigger_rad_s"] is not None and case["gazebo_speed_at_trigger_rad_s"] > STOP_ARM_RAD_S

        if kind == "C":
            cancel = node.wait_future(handle.cancel_goal_async(), 20.0)
            case["cancel_accepted"] = bool(cancel.goals_canceling)
        else:
            node.safety_level = 2  # SafetyState.STOP_REQUIRED

        response = node.wait_future(result_future, 60.0)
        status, error = node.record_result(response)
        case["action"] = node.last_result
        triggered = moving and not case["finished_before_trigger"]

        if kind == "C":
            case["action_as_expected"] = triggered and status == GoalStatus.STATUS_CANCELED and case["cancel_accepted"]
        else:
            case["action_as_expected"] = triggered and p_result_as_expected(status, node.last_result["error_code"])

        # Gazebo·joint_states 정지 시각을 찾는다(D-06 팔 기준 0.01 rad/s, 0.5 s 유지)
        stop_time = None
        deadline_sim = trigger + STOP_SEARCH_SECONDS

        while node.sim_now() < deadline_sim:
            node.wait_sim_guarded(0.25)
            gazebo = node.observer.since(trigger - tracking.GAZEBO_SPEED_WINDOW_SECONDS)
            series = [
                item for item in joint_speed_series(
                    [(item["stamp"], item["joints"]) for item in gazebo],
                    tracking.GAZEBO_SPEED_WINDOW_SECONDS,
                )
                if item[0] >= trigger
            ]
            stop_time = first_stable_below(series, STOP_ARM_RAD_S, STOP_HOLD_SECONDS)

            if stop_time is not None:
                break

        reported = [
            (sample["stamp"], max(abs(value) for value in sample["velocity"]))
            for sample in node.joint_samples(trigger)
        ]
        reported_stop = first_stable_below(reported, STOP_ARM_RAD_S, STOP_HOLD_SECONDS)

        case["stop_time_gazebo_s"] = None if stop_time is None else stop_time - trigger
        case["stop_time_joint_states_s"] = None if reported_stop is None else reported_stop - trigger
        case["a4_reference_time"] = trigger

        if stop_time is None:
            case["aborted"] = "Gazebo 정지 미확인"
        else:
            end = stop_time + hold_seconds

            while node.sim_now() < end:
                node.wait_sim_guarded(min(0.5, end - node.sim_now() + 0.01))

            node.wait_records(end)

            # 처짐 기준: Gazebo 정지 시각에 가장 가까운 각 경로의 관절각
            at_stop = min(node.observer.since(stop_time), key=lambda item: item["stamp"])
            reference_gazebo = [at_stop["joints"][joint] for joint in ARM_JOINTS]
            reference = min(node.joint_samples(stop_time - 0.05, end),
                            key=lambda sample: abs(sample["stamp"] - stop_time))["position"]
            case["reference_rad"] = {"joint_states": reference, "gazebo": reference_gazebo}
            measure_window(node, case, stop_time, end, reference, box_name, box_reference, reference_gazebo)

        if kind == "P":
            node.safety_level = 0  # SafetyState.CLEAR
            case["arm_allowed_restored"] = node.wait_arm_allowed()

            if not case["arm_allowed_restored"]:
                case["aborted"] = "P 뒤 arm_allowed 복구 안 됨"

        return case

    # 하중 단계 하나를 실행한다
    def run_stage(node, mass, arguments, criteria, output):
        report = tracking.StageReport(mass)
        report.data["cases"] = []

        # 이 단계의 이동 결과 기록(같은 목록을 결과 JSON에 그대로 쓴다)
        node.move_log = []
        report.data["moves"] = node.move_log
        suffix = uuid.uuid4().hex[:8]
        box_name = f"payload_box_{suffix}" if mass > 0 else ""
        stand_name = f"payload_stand_{suffix}"
        reference = None

        print(f"[INFO] ===== {mass} kg 단계 =====", flush=True)

        # 실행 한 건을 판정해 기록하고 진행을 출력한다
        def add(case):
            case["judgment"] = judge_case(case, criteria)
            report.data["cases"].append(case)
            mark = "FAIL" if case_failed(case) else "PASS"
            print(
                f"[{mark}] {mass} kg {case['label']}: 처짐 js {case.get('deviation_joint_states_rad')}, "
                f"gz {case.get('deviation_gazebo_rad')}, 결과 {case.get('action', {}).get('error_code')!r}, "
                f"STOPPED {case.get('a4', {}).get('stopped_fraction')}",
                flush=True,
            )
            (output / f"stage_{mass:g}kg.json").write_text(
                json.dumps(to_json(report.data), indent=2, ensure_ascii=False) + "\n",
            )

        try:
            node.move_phase = "start"
            status, _ = node.move(tracking.POSES["neutral"])
            report.check("시작 자세", status == GoalStatus.STATUS_SUCCEEDED, f"{node.last_result}")

            if mass > 0:
                node.move_phase = "attach"
                reference = tracking.attach_box(node, report, mass, box_name, stand_name)

            if "H" in arguments.scenarios:
                for repeat in range(1, arguments.repeats + 1):
                    for pose in arguments.poses:
                        node.move_phase = f"H/{pose}/{repeat}"
                        add(hold_run(node, mass, pose, repeat, arguments.hold, box_name, reference))

            for kind in ("C", "P"):
                if kind in arguments.scenarios:
                    for repeat in range(1, arguments.repeats + 1):
                        node.move_phase = f"{kind}/{repeat}"
                        add(stop_run(node, kind, mass, repeat, arguments.hold, box_name, reference))

            if mass > 0:
                node.move_phase = "release"
                tracking.release_box(node, report, box_name)

            node.move_phase = "return"
            status, _ = node.move(tracking.POSES["neutral"])
            report.check("복귀", status == GoalStatus.STATUS_SUCCEEDED, f"{node.last_result}")

        except tracking.TiltExceeded as error:
            report.check("차체 기울기", False, str(error))
            report.data["aborted"] = str(error)

        except RuntimeError as error:
            report.check("시험 진행", False, str(error))
            report.data["aborted"] = str(error)

        finally:
            node.safety_level = 0

        report.data["a2_h3"] = judge_stage(
            report.data["cases"], arguments.scenarios, arguments.repeats, arguments.poses, criteria,
        )
        (output / f"stage_{mass:g}kg.json").write_text(
            json.dumps(to_json(report.data), indent=2, ensure_ascii=False) + "\n",
        )

        return report

    # 사전 조건을 확인한다. 하나라도 실패하면 (False, 상세)이며 우회하지 않는다
    def preconditions(node):
        detail = {}

        detail["protected_arm_server"] = node.protected_client.wait_for_server(timeout_sec=15.0)
        detail["tool_command_service"] = node.tool_client.wait_for_service(timeout_sec=15.0)
        detail["lease_check_service"] = node.lease_probe.wait_for_service(timeout_sec=15.0)
        detail["arm_allowed"] = node.wait_arm_allowed()

        # 이 도구의 joint_states 기록이 쌓였는지(궤적 시간 계산에 필요). 벽시계 15 s 상한
        deadline = time.monotonic() + 15.0

        while time.monotonic() < deadline and not node.joint_samples(-math.inf):
            time.sleep(0.1)

        detail["joint_states_received"] = bool(node.joint_samples(-math.inf))
        time.sleep(1.0)

        latest = node.latest_actuation()
        detail["actuation_latest"] = latest
        detail["actuation_source_not_mock"] = bool(latest) and latest["source_id"] != "mock_a4"

        # SafetyState 발행자가 이 도구 하나여야 한다(B4가 떠 있으면 두 세션이 섞인다)
        detail["safety_state_publishers"] = node.count_publishers(node.safety_topic)
        detail["safety_double_only"] = detail["safety_state_publishers"] == 1

        # 제어기 직접 Action을 이 도구가 만들지 않았는지
        detail["no_direct_arm_client"] = node.arm_client is None

        keys = (
            "protected_arm_server", "tool_command_service", "lease_check_service", "arm_allowed",
            "joint_states_received",
            "actuation_source_not_mock", "safety_double_only", "no_direct_arm_client",
        )

        return all(detail[key] for key in keys), detail

    return {
        "rclpy": rclpy,
        "Tester": A4PayloadTester,
        "run_stage": run_stage,
        "preconditions": preconditions,
        "ARM_JOINTS": ARM_JOINTS,
        "tracking": tracking,
    }


# 명령행 인자를 읽어 단계별 시험을 실행하고 결과 파일을 남긴다
def main():
    parser = build_parser()
    arguments = parser.parse_args()

    runtime = build_runtime()
    tracking = runtime["tracking"]

    problems = validate_arguments(arguments, tracking.POSES, tracking.MAX_BOX_MASS_KG)

    if problems:
        parser.error("; ".join(problems))

    criteria = load_criteria(arguments.criteria)
    mismatch = condition_mismatch(arguments.masses, arguments.poses, arguments.repeats, arguments.hold, criteria)

    stamp = datetime.now(ZoneInfo("Asia/Seoul")).strftime("%Y%m%d_%H%M%S")
    output = arguments.output or WORKSPACE / "log/a2_payload_a4" / stamp

    if output.exists() and any(output.iterdir()):
        parser.error(f"{output}이 비어 있지 않음")

    output.mkdir(parents=True, exist_ok=True)

    from ament_index_python.packages import get_package_share_directory
    from rclpy.executors import SingleThreadedExecutor

    from gazebo_observer import GazeboObserver, describe_environment, fetch_robot_description

    share = Path(get_package_share_directory("ax_description"))
    limits = yaml.safe_load((share / "config/arm_joint_limits.yaml").read_text())["joint_limits"]
    authority = make_authority(stamp)

    rclpy = runtime["rclpy"]
    rclpy.init()

    node = runtime["Tester"](arguments.robot_id, limits, authority, arguments.safety_stamp_margin)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    bypasses = [
        "A4 flags enable_simulation_drive/enable_simulation_arm/arm_operation_verified=true (development)",
        f"A4 arm limits file {arguments.arm_limits_file} (development, not validated)",
        "A3 lease_check policy dev_allow (DEV_POLICY_ALLOW, not operational A3)",
        f"AUTH_C_MANIPULATION with fake goal_id {authority['goal_id']} (no C4 Goal)",
        f"B4 not running; SafetyState test double source_id {SAFETY_DOUBLE_SOURCE}, "
        f"stamp margin {arguments.safety_stamp_margin} s",
        "suction attach is a fixed joint (no vacuum physics); provisional effort limits",
    ]

    summary = {
        "robot_id": arguments.robot_id,
        "status": "failed",
        "bypasses": bypasses,
        "authority": authority,
        "criteria_file": str(arguments.criteria),
        "criteria_sha256": file_sha256(arguments.criteria),
        "arm_limits_file": str(arguments.arm_limits_file),
        "arm_limits_sha256": file_sha256(arguments.arm_limits_file),
        "condition_mismatch": mismatch,
        "masses_kg": arguments.masses,
        "poses": arguments.poses,
        "scenarios": arguments.scenarios,
        "repeats": arguments.repeats,
        "hold_seconds": arguments.hold,
        "stop_path": [STOP_FROM_POSE, STOP_TO_POSE],
        "stop_trigger_after_s": STOP_TRIGGER_AFTER_SECONDS,
    }
    reports = []
    wall_start = time.monotonic()

    try:
        urdf = fetch_robot_description(node, arguments.robot_id)
        summary["robot_description_sha256"] = hashlib.sha256(urdf.encode()).hexdigest()
        node.observer = GazeboObserver(arguments.robot_id, urdf, runtime["ARM_JOINTS"], "gripper_base_link", "epick_tcp")

        try:
            node.observer.start()
        except RuntimeError as error:
            raise RuntimeError(f"{error}\n{describe_environment(node, arguments.robot_id)}") from None

        if not node.observer.wait_ready():
            raise RuntimeError("Gazebo 관측 없음\n" + describe_environment(node, arguments.robot_id))

        sim_start = node.sim_now()
        ok, detail = runtime["preconditions"](node)
        summary["preconditions"] = detail

        if not ok:
            summary["status"] = "aborted"
            summary["aborted"] = "precondition"
            print(f"[FAIL] 사전 조건: {json.dumps(to_json(detail), ensure_ascii=False)}", flush=True)
        else:
            for mass in arguments.masses:
                report = runtime["run_stage"](node, mass, arguments, criteria, output)
                reports.append(report)

                if "aborted" in report.data:
                    print("[INFO] 시험 중단으로 다음 단계를 건너뜀", flush=True)
                    break

            summary["status"] = "completed" if len(reports) == len(arguments.masses) and not any(
                "aborted" in report.data for report in reports) else "aborted"

        summary["sim_elapsed_s"] = node.sim_now() - sim_start
        summary["wall_elapsed_s"] = time.monotonic() - wall_start

    except KeyboardInterrupt:
        summary["status"] = "interrupted"

    finally:
        node.stop_safety()
        summary["safety_double_publish"] = node.safety_publish_gaps()

        if node.observer is not None:
            node.observer.stop()

        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

    a2_h3 = [group for report in reports for group in report.data.get("a2_h3", [])]
    structural = sum(report.failures() for report in reports)
    case_failures = [
        f"{report.data['box_mass_kg']} kg {case['label']}"
        for report in reports for case in report.data.get("cases", []) if case_failed(case)
    ]

    summary["stage_structural_failures"] = structural
    summary["case_failures"] = case_failures
    summary["a2_h3"] = a2_h3
    summary["judgment"] = (
        PASS if summary["status"] == "completed" and not mismatch and not structural and a2_h3
        and all(group["result"] == PASS for group in a2_h3) else FAIL
    )

    if mismatch:
        summary["judgment_note"] = f"시험 조건이 기준 파일과 다름 {mismatch}: 기준 판정 FAIL로 둔다"

    (output / "summary.json").write_text(json.dumps(to_json(summary), indent=2, ensure_ascii=False) + "\n")

    print(f"결과: {output}", flush=True)
    print(f"상태 {summary['status']}, 판정 {summary['judgment']}, 실패 실행 {len(case_failures)}건", flush=True)

    if summary["status"] == "interrupted":
        sys.exit(130)

    sys.exit(0 if summary["judgment"] == PASS else 1)


if __name__ == "__main__":
    main()
