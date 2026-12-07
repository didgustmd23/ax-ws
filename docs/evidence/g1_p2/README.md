# A4/B4 G1·P2 기준 및 검증 증거

## 상태

- 기준 파일: [`g1_p2_criteria_dev.yaml`](../../src/ax_safety/config/g1_p2_criteria_dev.yaml)
- 담당: A4/B4
- 상태: 개발용 제안 초안, 팀 승인 전
- 실행일: 2026-12-06
- 브랜치: `feature/sy`
- 기준 커밋: `2a0f18b`
- 공통 계약 변경: 없음

이 문서는 기존 팀 기준 문서와 같은 방식으로 환경·명령·결과를 남긴다.
운영 또는 실물 안전 인증 결과가 아니며, 기준이 확정되기 전의 재현·회귀 증거다.

## 기준 출처

| 항목 | 출처 | 이 문서에서의 상태 |
|---|---|---|
| RTF 모니터링 범위 0.5–1.5 | `INTERFACE_CONTRACT.md` D-09 | 계약 확정값 |
| 실제 정지 속도·유지 0.5 s | `INTERFACE_CONTRACT.md` D-06 | 계약 확정값 |
| 센서 stamp age/수신 공백 0.25 s | D-05 및 현재 B4 안전 기본값 | 안전 조건 유지, P2 성능값 아님 |
| 차체 ground-truth 이동 | Issue #112, `wheel_slip` 증거 | 기록 전용, 판정 미확정 |
| 1·2·4대 P2 비교 | `DETAILED_DESIGN.md` §13.2 | 시험 절차 확정, 합격 수치 미확정 |

## 실행 결과

### 정적·회귀 검증

| 대상 | 명령/방법 | 결과 |
|---|---|---|
| B4 #97 | `python3 -m unittest tools/tests/test_b4_issue97_regression.py` 및 B4 규칙 시험 | 18개 회귀/규칙 시험 통과 |
| A4 #99/#100/#111 | `python3 -m unittest tools/tests/test_a4_protected_arm_regression.py` | 회귀 시험 통과. terminal goal 취소 차단·fail-closed 사유·sim-time hold 확인 |
| YAML 구조 | PyYAML 파싱 및 확정값 assertion | `YAML_OK` |
| ROS2 시뮬레이션 시간·정지 | `test_a4_b4_sim_clock_params_ros.py` | 42개 통과 |
| ROS2 정지 확인 | `test_a4_stop_confirmation_ros.py` + `AX_GATE_BIN` 지정 | 2개 통과 |
| A4 보호 Action Schema 2 | `test_a4_protected_arm_schema_ros.py` + `AX_PROTECTED_ARM_BIN` 지정 | 3개 통과. `/unused/controller`와 테스트 publisher 사용 |
| 소스 공백 | `git diff --check` | 통과 |

### ROS2 Jazzy 빌드·패키지 테스트

WSL Ubuntu 24.04에서 다음 명령을 수행한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ax_safety --symlink-install
colcon test --packages-select ax_safety
colcon test-result --verbose
```

실행 결과:

```text
colcon build --packages-select ax_interfaces ax_safety --symlink-install
  Summary: 2 packages finished

colcon test --packages-select ax_safety
  Summary: 5 tests, 0 errors, 0 failures, 0 skipped

test_a4_b4_sim_clock_params_ros.py
  Ran 42 tests ... OK

test_a4_stop_confirmation_ros.py
  Ran 2 tests ... OK
```

이 시험은 A4/B4 회귀와 패키지 빌드를 확인하지만, 4대 Gazebo P2 실측을 대체하지 않는다.

## 2026-12-06 실제 Gazebo 관측

기존 [`simulation.launch.py`](../../src/ax_control/launch/simulation.launch.py)만 사용해
신규 수집기를 만들지 않고 각 조건을 실행했다. 측정값은 현재 WSL 환경의 관측값이며,
P2 합격 기준으로 사용하지 않는다.

| 로봇 수 | 조건 | 관측 결과 | 판정 |
|---:|---|---|---|
| 1 | `sensors:=true`, `safety:=false` | Gazebo controller 활성화, RTF 샘플 약 `0.000229–0.001209`, Gazebo CPU 약 `124%`, RSS 약 `1,379,916 KiB` | `not_judged` |
| 2 | `sensors:=true`, `safety:=false` | Gazebo controller 2대 활성화, RTF 샘플 약 `0.000238`, CPU 약 `39.1%`, RSS 약 `1,140,948 KiB` | `not_judged` |
| 4 | `sensors:=true`, `safety:=false` | robot_1~robot_4 controller spawner 활성화, CPU 약 `26.9%`, RSS 약 `734,620 KiB`; RTF 표본 확보 실패 | `incomplete/not_judged` |

CPU/RSS는 `ps`의 Gazebo 프로세스 단일 표본이며 시스템 전체 자원 사용량이 아니다.
GPU 사용량은 수집하지 못했다. RTF는 Gazebo `/stats`의 단일 또는 소수 표본이라
P2 허용 하한을 확정하지 않는다.

## #97 저 RTF 센서 관측

1대 센서 실행에서 기존 ROS topic을 직접 확인했다.

```text
front_lidar scan average rate: 2.247 Hz
minimum observed gap: 0.328 s
maximum observed gap: 0.596 s
```

같은 유형의 `safety:=true` 실행에서는 다음 상태를 확인했다.

```text
validity_reason: SENSOR_STALE
reason_code: SENSOR_STALE
sensor_valid: false
front_sensor_valid: false
rear_sensor_valid: false
level: 3
```

따라서 Issue #97의 “수신 공백이 0.25 s를 넘으면 B4가 SENSOR_STALE로 fail-closed” 현상은
현재 WSL/Gazebo 조건에서 재현되었다. 이 결과는 기준 완화 근거가 아니라, 낮은 RTF를
성능 `not_judged`로 두면서 안전 차단은 유지해야 한다는 근거다.

추가 clean-session 관측에서는 front lidar가 약 3.78 Hz, 수신 간격 0.230~0.316 s였다.
이는 실제 수신 지연·공백의 관측값이며, 센서 자체·Gazebo·bridge·WSL 중 어느 하나를
단독 원인으로 확정한 결과가 아니다. 센서/bridge 부하, 초기화 상태, 잔존 프로세스,
측정 시점은 원인 후보로만 기록한다.

### Gazebo P2 실측

현재 저장소에서 확인된 상태:

- Gazebo 실행 도구(`gz`)와 ROS2 Jazzy는 WSL에서 사용 가능하다.
- WSL에서 `gz sim --versions` 결과는 `8.15.0`이다.
- 그러나 1·2·4대 동일 조건 비교와 4대 동시 부하를 자동 실행하는 승인된 런처/수집기가 없다.
- 따라서 #96/#113의 RTF·자원·지연 합격값은 `not_judged`로 둔다.
- #112의 차체 이동도 ground-truth 수집 결과가 없는 상태에서는 `recorded`/`not_judged`다.

## Issue별 현재 판정

| Issue | 현재 결과 | 근거 | 남은 작업 |
|---|---|---|---|
| #96 | 부분 완료 | D-09의 RTF 0.5–1.5 감시 범위는 확인 | P2 합격 하한과 자원 기준은 1·2·4대 실측 및 팀 승인 필요 |
| #97 | 부분 완료 | 0.25 s와 `CLOCK_BOOTTIME` 회귀, 저 RTF에서 0.230~0.316 s 수신 간격 및 `SENSOR_STALE` 관측 | 원인 단정 없이 동일 구간의 RTF·scan·SafetyState 동시 계측과 정책 협의 필요 |
| #111 | 해결된 구현·회귀 검증 | A4 C++는 `std::chrono::steady_clock`, 정지 유지 구간은 ROS sim time 사용. B4의 `CLOCK_BOOTTIME`과 구분 | 실제 A2 controller 결과 순서와 함께 재시험 필요 |
| #112 | 미검증 | 현재 월드 실행 시도에서 sim time 0.045 s/60 s, `KeyError: stop`; ground-truth 비교값 없음 | Gazebo pose·odom·slip1·하중 시험 필요 |
| #113 | 미검증 | Gazebo 8.15.0만 확인, P2 런처 없음 | 4대 실행·자원·RTF·지연 수집기 필요 |
| #99 | 안전 처리 개선·구현 회귀 검증 | fail-closed 사유 기록과 안전 차단 경로 회귀 통과. 원문의 모든 SAFETY_STOP 원인이 제거되었다고 단정하지 않음 | 실제 A3/A2 Action 연결과 arm_allowed=true 정상 경로 재시험 필요 |
| #100 | 구현 회귀 검증 | terminal goal 취소 차단 및 취소 예외 격리 회귀 통과 | 실제 controller Action terminal/cancel race 재시험 필요 |

이번 실제 센서 시험으로 #97의 남은 작업은 “저 RTF 재현”에서 “계약상 성능 판정과
안전 차단 정책의 팀 승인”으로 좁혀졌다. 수신 공백은 재현했지만 RTF·자원 합격값은
확정하지 않았다.

`부분 완료`는 구현 또는 계약 확인은 끝났지만 실제 Issue 조건 전체를 재현하지 못했다는 뜻이다.
`해결된 구현·회귀 검증`은 현재 코드와 ROS 회귀 시험 범위에서 해결되었지만 운영 통합 승인을 의미하지 않는다.

### #99·#111 시계와 안전 처리의 정확한 범위

- #99의 로컬 수정은 실패 검사의 사유 기록과 fail-closed 처리 경로를 개선한 것이다.
  Issue 원문에 있는 `arm_allowed=true` 상태의 모든 간헐 `SAFETY_STOP` 원인이 제거되었다고
  판정할 실제 A2/A3 재현 근거는 아직 없다.
- #111에서 A4 C++ `protected_arm_server.cpp`의 서버 timeout·수신 경과시간은
  `std::chrono::steady_clock`을 사용한다. 정지 유지 판정의 물리 구간은 ROS sim time을
  사용한다. `CLOCK_BOOTTIME`은 B4 Python 수신 간격 측정에만 사용하며 A4 C++의 시계가 아니다.

## 실측 절차

1. world/model/controller/sensor 설정과 커밋 ID/SHA-256을 고정한다.
2. 1·2·4대 조건에서 모든 로봇을 대기시킨 뒤 개별 주행한다.
3. 별도로 4대 동시 주행 부하를 실행한다.
4. `/clock`, RTF, CPU/GPU/memory, 센서 수신 공백, 상태 만료, 명령 지연을 수집한다.
5. A4 정지 요청부터 D-06 조건 진입까지의 시간을 기록한다.
6. Gazebo `base_link` pose와 `odom`을 같은 sim-time 구간에서 비교한다.
7. 기준값이 없는 항목은 PASS/FAIL로 승격하지 않고 `not_judged`로 남긴다.

## 계약 변경 제안

현재 파일은 공통 계약을 변경하지 않는다. 다음은 별도 승인 대상이다.

- #97: 낮은 RTF에서 성능 판정은 보류하되 `SENSOR_STALE` 안전 차단은 유지한다는 문구 추가
- #112: STOPPED에 차체 ground-truth 또는 센서 기반 증거를 포함할지 결정
- #96/#113: P2 RTF·자원·지연 합격 프로파일을 `DETAILED_DESIGN.md` §13.2에 추가

## 제한 및 선행 작업

- 4대 P2 실측: 승인된 다중 로봇 런처와 수집기 필요
- #112 실측: Gazebo ground-truth pose 기록과 slip1/하중 시나리오 필요
- #97 ROS 통합 재현: 10 Hz LaserScan, RTF 제어, DDS 수신 공백 계측 필요
- #111 ROS 통합 재현: A2 FollowJointTrajectory와 A3 lease 서버를 함께 실행해야 함
- #99/#100 통합 재시험: A2 controller Action 및 A3 권한 서버가 필요함

## #112 재측정 시도 결과

기존 [`drive_eval.v3.py`](../../docs/evidence/wheel_slip/attachments/drive_candidate/drive_eval.v3.py)를
현재 작업공간에서 `robot_2`, `--stops-only`로 실행했다. 원본 파일은 수정하지 않고
실행 시점에 현재 월드명과 import 경로만 치환했다.

- 도구가 `ax_test.world`를 고정하지만 현재 `simulation.launch.py`의 허용 월드는
  `planned/ax_warehouse.world`, `planned/ax_warehouse_plain.world`다.
- 도구의 import 경로는 당시 `$HOME/ax_ws/src/ax_control/scripts`로 고정되어 있어
  실행 시 현재 작업공간 경로를 주입해야 했다.
- 60초 동안 Gazebo sim time이 약 0.045초만 진행되어 표본 부족으로 `KeyError: stop`이
  발생했다. 새 차체 이동값이나 A4 STOPPED 비교값은 생성되지 않았다.
- 기존 `wheel_slip` 결과값은 그대로 보존하며, 새 측정값으로 갱신하지 않는다.

## A2/A3 실제 연동 시험 결과

[`test_a4_protected_arm_schema_ros.py`](../../tools/tests/test_a4_protected_arm_schema_ros.py)는
현재 빌드된 A4 보호 서버와 실제 ROS Action client를 연결해 3개 시험을 통과했다.
그러나 다음 이유로 #99/#100/#111의 실제 A2/A3 종단시험은 아니다.

- controller Action은 `/unused/controller`로 지정되어 실제 A2 `FollowJointTrajectory`가 아님
- A3 lease는 실제 운영 lease 서버가 아니라 테스트 입력 조건임
- SafetyState/ActuationState는 테스트 publisher가 주입함

실제 종단시험에는 A2 controller Action과 A3 lease 서버를 같은 ROS domain에서 함께
실행하고, A4가 `/ax/<robot_id>/arm_controller/follow_joint_trajectory`와
`/ax/<robot_id>/executor/lease/check_command`를 실제로 발견하는지 확인해야 한다.

## 2026-12-06 RTF 원인 분리 재측정

이전 시험에서 고아화된 `gz sim` 프로세스 2개를 확인하고 해당 PID만 종료한 뒤,
새 ROS domain과 Gazebo partition으로 재측정했다. WSL은 6 CPU·15 GiB 메모리와
NVIDIA GPU 패스스루가 확인되었으며 메모리 고갈은 관찰되지 않았다.

| 조건 | 관찰 결과 | 판정 |
|---|---|---|
| 1대, sensors=false | 워밍업 후 instantaneous RTF 0.541~0.781 | 기준선 기록 |
| 2대, sensors=false | 워밍업 후 instantaneous RTF 0.433~0.606 | 기준선 기록 |
| 4대, sensors=false | 30초 내 `/stats` 표본 미확보 | 미검증 |
| 1대, sensors=true | RTF 0.00026~0.005, front lidar 약 3.78 Hz, 간격 0.230~0.316 s | 센서 부하 관찰 |

센서 비활성 조건은 워밍업 후 RTF가 회복되었고, 센서 활성 조건은 sim-time 진행이
극도로 느려졌다. 따라서 이전의 낮은 RTF는 WSL 메모리 부족 단독 원인이 아니라
센서/bridge 부하, 초기화 직후 샘플, 잔존 프로세스, instantaneous와 누적 RTF를
혼합한 측정 방식의 영향을 함께 받는다. 이 결과는 P2 합격 수치를 확정하지 않는다.

## #112 현재 월드 재측정 시도

기존 `drive_eval.v3.py`를 파일 수정 없이 실행 시점에 `WORLD=ax_warehouse`와
현재 `src/ax_control/scripts` import 경로로 치환하여 `robot_2`, `--stops-only`,
`0.3 m/s` 조건으로 실행했다. 60초 동안 Gazebo sim time이 약 0.045초만 진행되어
표본 부족으로 `status=failed`, `clock.rtf=0.000748`, `KeyError: stop`으로 종료됐다.
차체 이동량과 A4 STOPPED 비교값은 확보하지 못했으며 기존 wheel-slip 결과는 보존한다.
