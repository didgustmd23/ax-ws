# A3 첫 과제: 모의 Action 결과를 Gazebo에서 보기

최신 C4 lease 토픽 구현과 현재 연동 제한은 아래 **2026-11-27 C4 lease 연결** 절을 참고한다.
초기 단독 개발 서버 설명과 실제 운영 권한 검사는 구분한다.

이 예제는 실제 적재 확인이 아니다. 모의 서버가 반환한 결과를 충돌 없는 정적
표시등으로 보여준다. EMPTY=빨강, STOWED=초록, UNKNOWN=노랑이다.
표시등 위치는 월드 좌표 (0, -3, 2) m이며 Entity Tree 이름은
`a3_mock_indicator_EMPTY`처럼 표시된다. 기존 로봇·월드·제어 코드는 변경하지 않는다.
시험 표시등은 Gazebo 종료 시 사라진다. 노드만 종료하면 마지막 표시등은 남는다.

## 준비

프로젝트 루트에서 기존 설명·제어 패키지를 Ubuntu에 빌드한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base /home/freem/ax_main_logs build \
  --base-paths src --build-base /home/freem/ax_main_build \
  --install-base /home/freem/ax_main_install \
  --packages-up-to ax_description ax_interfaces ax_control ax_task_executor
```

## 실행 (Ubuntu 터미널 3개)

기존 A3 모의 서버와 Gazebo를 먼저 종료한다. 각 터미널에서 프로젝트 루트로
이동하고 아래 환경을 설정한다. Gazebo와 표시 노드의 GZ_PARTITION은 같아야 한다.
위 빌드에는 A3 패키지도 포함된다. 빌드한 설치 환경을 source하면 아래 `ros2 run` 명령을 사용할 수 있다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/freem/ax_main_install/setup.bash
export GZ_PARTITION=a3_first_demo
```

터미널 1: 기존 창고와 과제 로봇 실행.

```bash
ros2 launch ax_control simulation.launch.py \
  world:=planned/ax_warehouse.world robots:=2 sensors:=false
```

터미널 2: 모의 결과 표시 노드 실행.

```bash
ros2 run ax_task_executor gazebo_mock_display
```

터미널 3: A3 모의 서버 실행.

```bash
ros2 run ax_task_executor mock_executor \
  --ros-args -p mock_load:=EMPTY
```

터미널 2와 3은 준비 후 계속 실행해 둔다.

## 요청 및 확인 (추가 Ubuntu 터미널)

같은 ROS 환경을 source한 후 요청한다.

```bash
ros2 action send_goal /ax/robot_2/executor/execute_local_task \
  ax_interfaces/action/ExecuteLocalTask \
  "{task_kind: 5, object_id: 'test_box', execution: {execution_id: 'visual-empty-001', operation: 'CONFIRM_LOAD'}}" \
  --feedback
```

응답은 `outcome: 2`, `load_state: 2`, `MOCK_EMPTY`, `ABORTED`가 정상이다.
표시 노드 로그에 `MOCK result displayed: EMPTY`가 나오면 Gazebo Entity Tree에서
`a3_mock_indicator_EMPTY`를 찾아 더블클릭해 해당 위치로 시야를 이동한다.
Gazebo 버전에 따라 우클릭 메뉴의 Move To 기능을 사용할 수 있다.
빨간 표시등은 빈 적재함이라는 **시험 응답**을 뜻한다. 실제 적재함이 비었음을
관측했다는 의미가 아니다. Gazebo에서 상자를 옮겨도 이 모의 결과는 바뀌지 않는다.

다른 결과는 서버의 `mock_load`를 `STOWED` 또는 `UNKNOWN`으로 변경해 재시작한 뒤
새 execution_id로 요청한다. 실제 관측·물리 작업 취소·운영 lease 검증은 이 모의 구현 범위 밖이다.

## W1: 기다리기·취소·동시 요청

실제 Action 실행은 `execute_action`에서 처리하며 기본 `mock_delay_s=0.5`초 동안
단조 시계로 기다린다. 대기 중에도 ROS 콜백을 처리하므로 상태 재발행과 취소가 동작한다.
`-p mock_delay_s:=5.0`으로 관찰 시간을 늘릴 수 있다(허용 0~30초).

- 한 로봇에서 다른 실행 ID의 작업이 진행 중이면 새 작업은 거절한다. 단 이미 끝난 실행 ID의
  재요청은 다른 작업 처리 중에도 받아 저장 결과만 돌려준다.
- 같은 실행 ID·동일 요청(재요청 Goal)은 기존 처리를 기다린 뒤 저장된 결과만 재사용한다.
  재요청 Goal은 상태 Topic(단계·revision)과 결과 표시를 다시 발행하지 않는다. 그래서 상태가
  `MOCK_VALIDATING`으로 되돌아가거나, 다른 작업 처리 중에 이전 작업으로 바뀌지 않는다.
- 취소는 Goal 단위다. 실제로 작업을 처리 중인 원래 Goal만 취소할 수 있고, 재요청 Goal의 취소
  요청은 거절한다(원래 작업은 계속된다). 원래 Goal을 취소하면 Action 상태와 결과가 모두 CANCELED다.
- 취소 시 `MOCK_CANCELING` → `MOCK_CANCELED`로 종료하고 CANCELED 결과를 SQLite에 저장한다.
- 취소된 실행 ID의 재요청은 취소 결과를 반환한다. 다시 시험하려면 새 ID가 필요하다.
- 취소 요청 중인 Action Goal은 CANCELED로 끝난다. 이미 완료된 취소 결과를 재조회하는
  새 Goal은 Action ABORTED와 ResultStatus.CANCELED를 반환한다.
- 완료 결과가 이미 저장됐으면 이를 뒤늦은 취소로 바꾸지 않는다.

현재는 외부 로봇 구동이 없는 모의 작업이라 취소 확인이 가능하다. C4·A4의 물리 정지나
안전한 해제까지 구현한 것은 아니다. 공통 Action 타입은 변경하지 않았다.
설치된 ros2 CLI에는 `--cancel-after`가 없으므로 실제 취소 검증은 테스트의
ActionClient.cancel_goal_async 경로로 수행한다.

## 중복 요청과 재시작

수락 전에 SQLite 원장에 로봇 ID·실행 ID·요청 내용·최초 `mock_load`를 저장한다.
같은 로봇의 같은 실행 ID와 같은 요청은 거절하지 않고 기존 실행 기록을 사용한다.
완료 결과가 있으면 그대로 반환하며, 수락 후 결과 저장 전에 재시작한 경우 최초 시험 입력으로
모의 결과를 완성한다. 이 복구 방식은 물리 명령이 없는 모의 서버에만 적용한다.
동일 ID로 물체·배정·작업 인자 등을 바꾸면 거절한다. 계약상 재전송 시 달라질 수 있는
`execution.task_revision`은 비교에서 제외한다. 다른 결과를 시험하려면 새 실행 ID를 사용한다.

기본 원장은 로봇별 보존 경로 `${ROS_HOME:-~/.ros}/ax_task_executor/<robot_id>/executions.sqlite3`다(시작 로그에 경로 출력).
**기록은 계속 남는다.** 재시작해도 같은 기본 경로를 쓰므로 이전에 수락한 실행·저장 결과가 그대로 유지된다.
그래서 예전에 쓴 `execution_id`를 다시 보내면 새로 처리하지 않고 저장된 결과를 돌려준다(요청 내용이 다르면 거절).
시험마다 새 `execution_id`를 쓰고, 기록 없이 새로 시작하려면
`--ros-args -p execution_db:=/절대/경로/executions.sqlite3`로 다른 경로를 지정한다.
원장 안 기록은 로봇 ID별로도 분리된다. 다른 경로를 쓰면 이전 기록은 그 원장에서 조회되지 않는다. 원장을 쓰지 못하면 요청을 거절하고, 결과 저장 실패 시 성공을 반환하지 않는다.
운영용 배정 검증·lease·물리 작업 복구는 별도 구현 대상이다.

## 로봇별 RobotTaskStatus 발행

각 모의 서버는 선택한 `robot_id`의 계약 Topic에 `RobotTaskStatus`를 발행한다.

| 서버 | 상태 Topic |
|---|---|
| `robot_id:=robot_1` | `/ax/robot_1/executor/status` |
| `robot_id:=robot_2` (기본) | `/ax/robot_2/executor/status` |
| `robot_id:=robot_3`·`robot_4` | `/ax/robot_3/executor/status`·`/ax/robot_4/executor/status` |

Action은 계약 경로 `/ax/<robot_id>/executor/execute_local_task`다(이전 `/a3_mock/<robot_id>/execute_local_task`에서 변경).
상태는 계속 `valid=false`·`MOCK_ONLY`이고 결과 오류 코드는 `MOCK_*`이므로, 같은 경로라도
소비자는 모의 결과임을 구분할 수 있다. 운영 A3와 같은 로봇에 동시에 띄우지 않는다.

상태 변경 시 즉시 발행하고, 단조 시계 타이머로 1초마다 재발행한다.
QoS는 reliable·transient_local·keep_last 1이다. 늦게 구독해도 마지막 상태를 받을 수 있다.
각 로봇 서버와 ROS 환경을 실행한 후 아래처럼 확인한다.

```bash
ros2 topic echo /ax/robot_1/executor/status ax_interfaces/msg/RobotTaskStatus \
  --qos-reliability reliable --qos-durability transient_local
# 다른 터미널: 로봇 2
ros2 topic echo /ax/robot_2/executor/status ax_interfaces/msg/RobotTaskStatus \
  --qos-reliability reliable --qos-durability transient_local
```

`local_phase`는 시작 시 `MOCK_IDLE`, 실행 검사 시 `MOCK_VALIDATING`, 확인 중 `MOCK_CHECKING_LOAD`,
결과에 따라 `MOCK_SUCCEEDED`·`MOCK_FAILED`·`MOCK_UNCERTAIN`이며,
취소는 `MOCK_CANCELING` → `MOCK_CANCELED`다.
`execution`에는 처리 중이거나 마지막으로 처리한 Goal의 식별 정보가 들어간다.
`last_result`는 마지막 처리 결과이며, 다음 작업 처리 중에는 이전 결과를 유지한다.
첫 결과 전에는 기본값(UNSPECIFIED)이다. `paused=false`는 이 모의 서버에 일시 정지
기능이 없다는 뜻이며 실제 로봇의 정지 여부가 아니다. 취소와 일시 정지는 서로 다르다.

`meta.schema_version=1`, `source_id=a3_mock_executor_<robot_id>`이며
`source_session_id`는 프로세스 시작마다 새로 생성한다. `revision`은 상태 변경 때만
증가하고 주기 재발행에서는 유지한다. 기본 `use_sim_time=true`로 ROS 시각을 기록하며,
`/clock`이 없으면 stamp는 0일 수 있다. Gazebo를 일시 정지해도 주기 발행은 계속된다.

**운영 상태로 사용하지 않는다.** 모든 메시지는 `meta.valid=false`,
`meta.validity_reason=MOCK_ONLY`로 표시한다. `last_result`가 SUCCEEDED여도
시험 결과일 뿐이다. 운영 A3 발행기와 같은 로봇·Topic에 동시에 띄우지 않는다.
재시작 시 상태는 새로운 세션의 `MOCK_IDLE`부터 시작하며, SQLite의 이전 결과는
해당 실행 ID로 재요청할 때 조회·반영한다. 거절된 요청은 현재 실행 상태를 바꾸지 않는다.

표시가 없으면 Gazebo가 재생 중인지, world 이름(기본 ax_test)과 GZ_PARTITION이 같은지
확인한다. 서비스 연결 실패 시 표시 노드는 경고를 출력하고 재시도한다.

## 로봇 1에서도 실행하기

기본 `robot_id`는 `robot_2`이므로 기존 로봇 2 명령은 그대로 사용할 수 있다.
로봇 1은 위와 같은 빌드·환경 설정 후 별도 터미널 두 개에서 실행한다.
두 로봇을 함께 시험할 때도 Gazebo는 한 번만 실행한다.

```bash
# 로봇 1 표시 노드 (별도 터미널)
ros2 run ax_task_executor gazebo_mock_display --ros-args \
  -r __node:=a3_gazebo_mock_display_robot_1 -p robot_id:=robot_1
```

```bash
# 로봇 1 모의 서버 (별도 터미널)
ros2 run ax_task_executor mock_executor --ros-args \
  -r __node:=a3_mock_executor_robot_1 -p robot_id:=robot_1 -p mock_load:=EMPTY
```

```bash
# 요청 (추가 터미널)
ros2 action send_goal /ax/robot_1/executor/execute_local_task \
  ax_interfaces/action/ExecuteLocalTask \
  "{task_kind: 5, object_id: 'test_box', execution: {execution_id: 'robot1-empty-001', operation: 'CONFIRM_LOAD'}}" \
  --feedback
```

로봇 1 결과는 `/a3_mock/robot_1/result_display`로 전달하며,
표시등은 `a3_mock_indicator_robot_1_EMPTY`처럼 생성된다. 위치는 (-1, -3, 2) m다.
로봇 3·4도 같은 방식이다(`/a3_mock/robot_3/result_display`, `a3_mock_indicator_robot_3_*`).
표시 위치 x는 robot_3 −2 m, robot_4 1 m이며 0.6 m 상자가 겹치지 않는다.
로봇 2의 기존 결과 Topic·표시등 이름·위치는 유지된다. 각 표시 노드는 자기 로봇의
표시등만 제거하므로 두 결과가 서로 덮어쓰이지 않는다.
로봇 1도 STOWED·EMPTY·UNKNOWN 시험 입력만 사용하며 실제 로봇 구동·적재 관측은 하지 않는다.

## 확인한 범위

분리된 headless Gazebo 시험 월드에서 EMPTY Action 응답과
scene/info의 `a3_mock_indicator_EMPTY` 생성 확인. 실제 GUI의 색상·시야는 수동 확인 대상이다.

로봇 1 추가 후 ROS 환경에서 `python3 tools/tests/test_a3_mock_robots.py`로 두 로봇의
Action 경로·결과 Topic과 STOWED·EMPTY·UNKNOWN 결과를 확인했다. Gazebo 서비스는
모의 호출로 대체하여 표시등 이름·위치·삭제 범위의 분리를 검사했다.
두 로봇의 Gazebo GUI 동시 표시는 별도 수동 확인 대상이다.

RobotTaskStatus 추가 검증은 같은 테스트 파일의
`test_status_late_subscriber_heartbeat_and_transitions`에 작성했다.
로봇별 늦은 구독·시계 정지 중 재발행·단계·결과·revision·세션 변경·저장 오류를 검사한다.
2026-11-09 WSL 자원 설정 조정 후 ROS 환경에서 상태 발행 검증을 포함한
4개 테스트가 모두 통과했다. 이후 현재 실행기 단계 머신을 연결하고 잘못된 전환·입력
차단 검증을 추가하여 6개, 이후 실제 Action 취소·진행 중 중복·다른 작업 차단 검증까지
추가하여 총 7개 테스트가 통과했다. 시뮬레이션 시계가 진행되지 않는 조건에서도
주기 발행과 늦은 구독을 확인했다. Gazebo GUI 동시 표시는 별도 확인 대상이다.
2026-11-12 Goal 단위 취소·재요청 비재발행·다른 작업 끼어들기·로봇 4대·계약 Action 경로·보존 원장(재시작 유지) 회귀 시험 6개를
추가했다(`MockExecutorRegressionTests`). 수정 전 코드에서는 이 중 5개가 실패했다. lease 서버는
`tools/tests/test_a3_lease_check.py`(15개, A2 `suction_tool_node.check_lease` 왕복 포함)로 확인했다.
Gazebo·실제 A2/A4 노드와의 실행 시험은 하지 않았다.

## CheckCommandLease 서버 (개발 정책)

`lease_check`는 계약 4.3·5.2절의 `/ax/<robot_id>/executor/lease/check_command`
(`CheckCommandLease`) 서버다. A2 `suction_tool_node`·A4가 명령 수락 전에 호출한다.
**실제 lease 판정은 없다.** 계약의 형식·권한·멱등·수락 기록 규칙만 구현하고,
lease 판정 자리는 개발 정책 파라미터가 대신한다.

```bash
# 기본: dev_deny(형식이 맞아도 LEASE_EXPIRED로 거절, 안전 쪽)
ros2 run ax_task_executor lease_check --ros-args -p robot_id:=robot_1
# 개발 시험: 형식·권한 검사를 통과하면 허용
ros2 run ax_task_executor lease_check --ros-args -p robot_id:=robot_1 -p policy:=dev_allow
```

| 파라미터 | 기본 | 뜻 |
|---|---|---|
| `robot_id` | `robot_2` | robot_1~robot_4. 요청의 `robot_id`가 다르면 거절 |
| `policy` | `dev_deny` | `dev_allow`(검사 통과 시 허용) 또는 `dev_deny` |
| `deny_reason` | `LEASE_EXPIRED` | `dev_deny`의 거절 사유. `LEASE_EXPIRED`·`LEASE_REVOKED`·`GOAL_MISMATCH`·`ASSIGNMENT_STALE`·`LEASE_RESYNC_UNCERTAIN` |
| `valid_for_s` | 2.0 | 허용 응답의 유효 시간(s). 0 초과 10 이하만 받는다(개발용 상한) |
| `lease_db` | 빈 값 → `${ROS_HOME:-~/.ros}/ax_task_executor/<robot_id>/lease_checks.sqlite3` | 확인 응답·수락 기록 SQLite(WAL 저널 + synchronous=FULL). 시작 로그에 경로 출력, WAL을 못 쓰는 파일 시스템이면 경고 |

정책과 관계없이 항상 하는 검사:
- `phase`·`command_source`·`authority`가 UNSPECIFIED이거나 `robot_id`가 다르면 거절한다.
- 권한별 필드: C 조작은 `execution_id`·`goal_id`(소문자 16진수 32자)·`lease_generation`>0, `local_task_kind`=0.
  A3 로컬은 `local_task_kind`=RETRACT_ARM, `goal_id` 빈 문자열, `lease_generation`=0, `SOURCE_A4_ARM`만.
- `request_id`·`execution_id`·`command_id`는 계약 문자 집합, `command_digest`는 SHA-256 소문자 16진수여야 한다.
- 형식·필드 오류는 모두 `AUTHORITY_INVALID`다(계약 D-13에서 요청 형식 오류를 포함하도록 정의).
- 멱등:
  - 같은 `request_id` 재전송은 기존 응답을 그대로 돌려준다(정책을 바꿔 재시작해도 같은 원장이면 같다).
  - 같은 `request_id`인데 내용이 다르면 `DUPLICATE_REQUEST`다.
  - 같은 `command_id`에 권한 필드·출처·digest가 다르면 `DUPLICATE_REQUEST`다.
  - 같은 `command_id`의 새 `request_id` ACCEPT는 기존 수락 기록 ID를 재사용하고 새 기록을 만들지 않는다.
  - `CONTINUE`는 그 `command_id`의 ACCEPT 수락 기록이 있을 때만 허용하며(없으면 `AUTHORITY_INVALID`) 새 기록을 만들지 않는다.
- 허용이면 수락 기록을 원장에 먼저 쓰고 응답한다. 기록에 실패하면 `A3_RECORD_FAILED`로 거절한다.
  이 코드는 계약 D-13의 `A3_RECORD_FAILED`다(요청자는 실행하지 않음).
- 허용 응답은 `reason_code=DEV_POLICY_ALLOW`이고 수락 기록 ID가 `devpolicy-`로 시작한다. 개발 정책 결과임을 구분할 수 있다.

lease 원장도 **계속 남는다.** 같은 `request_id`를 재사용하면 재시작·정책 변경 뒤에도 예전 응답이 돌아오고,
같은 `command_id`는 예전 수락 기록을 재사용한다. 시험마다 새 ID를 쓰고, 새로 시작하려면 `-p lease_db:=` 로 다른 경로를 지정한다.

**알려진 한계(응답 지연):** 단일 스레드 `lease_check`에 4개 클라이언트가 1000회 요청한 측정에서 10회 중 3회,
요청 1~2개가 0.8~2.5 s 늦게 서버에 도착했다(서버 처리는 0.03 s 이하, 측정 당시 loadavg 1~2).
A2의 lease 대기(0.5 s)를 넘기면 무응답 거절(안전 쪽)로 나타날 수 있다.
원인은 rclpy/rmw 서비스 처리 쪽으로 추정하지만 확정하지 못했다. 측정 자료는 `log/a3_executor_latency/20261112_210838`(작성 PC 기록, Git 제외)이다.
- 서버 언어와는 무관하다(C++ 서버도 같음). 서버 처리 시간이 길고 클라이언트가 여럿일 때 잦다.
- 원장을 WAL 저널(synchronous=FULL 유지)로 바꾼 뒤 처리 시간 p50이 22.8 → 6.1 ms로 줄었다.
  같은 시간대 비교에서 기한 초과 회차가 2/20 → 0/20이었다(표본이 작다).
- 클라이언트가 같은 `request_id`를 짧은 간격으로 재전송하면 안 된다. 재전송이 일어난 13회 중 12회에서
  서버가 같은 요청을 약 1만 6천 번 반복 수신해 다른 요청이 더 늦어졌다(rmw 중복 수신). 재전송이 먼저 응답받은 경우는 0건이었다.
  자료: `log/lease_latency_compare/20261112_215030/REPORT.md`·`REPORT_R.md`(작성 PC 기록, Git 제외).

구현하지 않은 것: lease 표·세대 발급·갱신·철회, 활성 `ManipulateObject` Goal과 `goal_id` 대조,
배정 유효성(`tA + H`)·위임 예산 허용 목록, 재동기화(`LEASE_RESYNC_UNCERTAIN` 판정), A3 로컬 작업의
"현재 실행 중 RETRACT_ARM" 대조, `valid_for_s`를 남은 lease 기한 이하로 줄이는 처리.
`dev_allow` 허용은 **운영 권한이 아니다.** 이 서버를 통과해도 실제 lease가 유효하다는 뜻이 아니다.

## 로컬 작업 실행기 한 프로세스 (local_task_executor)

`local_task_executor`는 한 노드 안에 `ExecuteLocalTask` Action 서버(모의 실행기와 같은 로직)와
`CheckCommandLease` 서비스를 함께 둔다(설계 11.1절).
기본 정책은 `operational`이다. D4가 확인한 배정과 A3가 등록한 실제 활성 Goal·lease가
없으면 거절한다. `dev_allow`·`dev_deny`는 명시적으로 지정하는 개발 시험 정책이다.
Action 처리 자체는 여전히 모의 `CONFIRM_LOAD`이며 실제 조작 실행기는 아니다.

```bash
ros2 run ax_task_executor local_task_executor --ros-args -p robot_id:=robot_1 -p policy:=dev_allow
```

- 구조
  - MultiThreadedExecutor(`threads`, 기본 4)가 콜백 그룹 3개를 돌린다.
    - lease: Reentrant 그룹. 요청 직렬 처리(계약 5.2절)는 콜백 그룹이 아니라 원장 잠금 + SQLite `BEGIN IMMEDIATE`가 보장한다.
    - Action: Reentrant 그룹(Goal 수락·취소·실행, 실행 대기 타이머).
    - 상태: MutuallyExclusive 그룹(1 Hz 상태 재발행).
  - 공유 상태 `ExecutorState`(현재 실행·진행 중 처리·취소 표시, 앞으로 C4 활성 Goal·lease 세대 자리)는 잠금 하나로 보호한다.
  - `ExecutorState` 잠금 안에서는 SQLite 쓰기·ROS 호출·await를 하지 않는다.
  - 운영 권한은 별도 `RuntimeAuthority` 잠금으로 보호한다. 잠금 순서는 RuntimeAuthority → LeaseLedger이며,
    권한 검사부터 SQLite 수락 기록 커밋까지 철회·재배정과 직렬화한다. 반대 순서로 취득하지 않는다.
  - 운영 판정은 `RuntimeAuthority`, 명시적 개발 정책은 `DevPolicyAuthority`가 맡는다.
  - 원장은 `${ROS_HOME:-~/.ros}/ax_task_executor/<robot_id>/`의 `executions.sqlite3`·`lease_checks.sqlite3`(분리)다.
- 기존 실행 파일과의 관계
  - `mock_executor`·`lease_check`는 호환용으로 그대로 둔다.
  - **같은 로봇에 local_task_executor와 동시에 띄우지 않는다.**
  - local_task_executor는 시작 때 같은 lease 서비스·Action 이름을 가진 다른 노드를 `name_check_s`(기본 1 s) 동안 찾고, 있으면 시작을 거절한다.
  - 반대 방향(기존 실행 파일이 나중에 시작)은 감지하지 않는다.
- 비교용 파라미터 `lease_mode`
  - `reentrant`(기본)
  - `mutex`: 같은 노드의 MutuallyExclusive 그룹
  - `dedicated`: 전용 노드 + 단일 스레드 실행기
  - WAL 이전 비교에서 mutex 4/6, dedicated 2/8 회차에 0.8~2.5 s 지연이 났고, reentrant는 0/8이었다.
- 지연 측정(2026-11-12, `tools/tests/test_a3_local_task_executor.py`의 지연 시험 그대로)
  - 조건: Action Goal이 계속 도는 동안 lease 1000회(클라이언트 4개), 새 command_id ACCEPT, WAL+FULL 기록.
  - 기준(미리 고정): p99 < 0.1 s, max < 0.5 s, 무응답 0.

| 부하 | 대상 | 기준 통과 | p50 | p99 최대 | max 최대 | loadavg |
|---|---|---|---|---|---|---|
| 낮음 | local_task_executor | 10/10 | 14.8 ms | 32 ms | 54 ms | 1.0~2.0 |
| 낮음 | 기존 lease_check 단독(대조) | 10/10 | 6.5 ms | 20 ms | 39 ms | 1.4~2.0 |
| 높음(자기 CPU 루프 2개) | local_task_executor | 10/10 | 14.6 ms | 34 ms | 48 ms | 1.7~3.6 |
| 높음 | 기존 lease_check 단독(대조) | 9/10 | 6.5 ms | 20 ms | 1.06 s | 1.9~3.5 |

  - 같은 시간대 번갈아 측정했다. 자료: `log/a3_local_executor_latency/20261112_233223`(작성 PC 기록, Git 제외).
  - 표본이 작아 "통합이 지연을 없앤다"고 단정하지 않는다. local_task_executor는 Action 처리와 함께 돌아 p50이 두 배쯤 길다.

## A4·A2 개발자용 연결 안내

### 팀 시뮬레이션에서 로봇 1·2 함께 실행

팀의 B2 `robot_ids` 인자와 같은 형식으로 A3·B3를 함께 실행한다.
다른 담당자의 A2/B1/B2/A4/B4 노드는 이 launch에서 시작하거나 설정을 바꾸지 않는다.
팀의 모델·시뮬레이션·위치 추정 실행 뒤 별도 터미널에서 사용한다.

```bash
ros2 launch ax_task_executor team_handoff.launch.py
# 로봇 2만 사용할 때 (ID와 모델의 개수·순서가 같아야 함):
ros2 launch ax_task_executor team_handoff.launch.py robot_ids:=robot_2 robot_models:=AX_2
```

- 기본 조합은 `robot_1,robot_2` / `AX_1,AX_2`이며 모델을 로봇 ID로 추측하지 않고 명시한다.
- 각 `/ax/<robot_id>` namespace에서 `local_task_executor`와 `corridor_observer`만 실행한다.
- A3는 `operational`, 시각은 팀 시뮬레이션과 같은 `use_sim_time=true`다.
- `regions_file`과 `map_revision`(기본 3)을 지정할 수 있다. B2 채택 지도와 B3 영역 번호를 맞췄으며,
  지도 교체 전 번호의 관측은 계속 UNKNOWN으로 차단한다. 영역 운영 승인은 별도다.
- 기존 같은 로봇의 A3·B3 노드는 먼저 종료한다. 중복 ID·모델 개수 불일치는 시작 전에 거절한다.
- 실행만으로 실제 배정·Goal·lease가 등록되거나, 모의 Action이 실제 조작으로 바뀌지 않는다.
  D4 배정 미확인은 거절, 미승인 B3 영역은 UNKNOWN을 유지한다.

선택적으로 내 C3·D3까지 함께 시작할 수 있다. 상대 노드는 별도로 준비하고, 팀에서 정한
ROS_DOMAIN_ID와 같은 /clock을 사용한다. 기존 실행 중인 내 노드와 중복해서 켜지 않는다.

```bash
ros2 launch ax_task_executor team_handoff.launch.py with_w3:=true
```

운영 A3↔D4 assignment 확인까지 같은 실행 구성으로 연결하려면 `with_d4:=true`를 지정한다.
이 옵션은 운영 입력 `/ax/fleet/tasks`에서만 D4 assignment publisher를 시작하며,
`/ax/dev/...` 개발 토픽을 운영 권한 경로로 승격하지 않는다.

```bash
ros2 launch ax_task_executor team_handoff.launch.py with_d4:=true \
  fleet_tasks_topic:=/ax/fleet/tasks
```

AX_1으로 명시한 로봇마다 C3 후보 게시 노드, 전체 로봇 목록을 받는 D3 노드 하나를 추가한다.
`corridor_database`로 D3 원장 경로를 지정할 수 있다. 기본 실행은 기존 A3/B3만 유지한다.
이 옵션은 C2/C4 입력·IK 검증기·D4 배정을 만들거나 B3/D3 승인값을 켜지 않는다.
현재 상대 구현에서 필요한 기능과 연결 한계는
[전체 연결 점검](../../docs/guides/KIM_TEAM_INTEGRATION_2026-11-17.md)에 기록했다.

현재 팀 소스의 연결 지점:

| 상대 코드 | A3/B3 제공 경로 | 현재 확인 범위 |
|---|---|---|
| A4 `protected_arm_server.cpp` | `/ax/<robot_id>/executor/lease/check_command` | ACCEPT/CONTINUE 형식·기록·기한, 전체 A4 물리 구동 통과는 아님 |
| D4 `input_source.py` | `/ax/<robot_id>/executor/status` | 같은 RobotTaskStatus 경로·로봇 번호, 모의 상태는 MOCK_ONLY 유지 |
| B2 위치 감독 | `/ax/<robot_id>/localization/health`, TF | B3가 팀의 위치·유효성 계약을 소비 |
| B4 `b4_risk_node.py` | `/ax/<robot_id>/perception/corridor_observation` | AX_1·AX_2 각각 B4 원본 코드로 정상·무효·만료·회복 시험 |

최신 D4는 ax_d4 패키지 실행, 상태 구독 TRANSIENT_LOCAL, use_sim_time 기본값과 설치 환경의
메시지 schema 조회를 반영했다. 이는 상태 수신·원장 실행 경로의 보완이며 **D4 실제 배정 확인 응답은
여전히 미구현**이다. A3의 배정 확인 요청·응답 처리와 주기 확인은 구현되어 있으며 이와 구분한다.
A3에서 잘못된 타입·시각으로 맞추거나 배정을 대신 승인하지 않는다.
실제 상대 브랜치/실행 환경의 추가 변경은 그 담당자와 별도 확인해야 한다.

```bash
python3 tools/tests/test_a3_b3_team_launch.py
python3 tools/tests/test_b3_b4_handoff_ros.py
```

### 운영 권한 검사 (`local_task_executor`, 기본 `policy:=operational`)

`runtime_authority.py`는 요청자가 적어 보낸 ID를 권한으로 믿지 않는다. 다음을 모두 검사한다.

- 배정: D4 응답이 현재 A 세션·요청 ID·배정 세대에 대응하고 `valid=true`이며,
  BOOTTIME 최초 요청 시각 `tA + min(validity_s, 2.0)` 안인지 확인한다.
  중복·이전 순번·다른 세션·이전 배정 응답은 권한을 연장하지 않는다.
- 활성 Goal: A3가 등록한 현재 execution_id와 부모 ManipulateObject UUID가 같은지 검사한다.
  작업 종료 뒤 지연 명령은 `GOAL_MISMATCH`로 거절한다.
- 세대·lease: A3가 등록한 현재 lease 세대와 일치하고, 만료·철회되지 않아야 한다.
  세대 불일치·철회는 `LEASE_REVOKED`, 기한 경과는 `LEASE_EXPIRED`다.
- 로컬 후퇴: 현재 등록 작업이 `RETRACT_ARM`이고 A4 출처·빈 부모 Goal·세대 0일 때만 허용한다.

허용 응답의 `valid_for_s`는 남은 실제 권한 시간 이하이다. 같은 request_id의 저장된 허용 응답도
철회·만료·작업 종료 후에는 허용 근거가 되지 않는다. SQLite 커밋 도중 기한이 지나면 응답은 거절이다.
재시작 시 과거 수락 기록은 보존하되 라이브 권한은 복구하지 않고 새 배정 확인부터 요구한다.

연결 순서(실제 A3 dispatcher용 내부 API, 외부 명령 요청에서 호출하면 안 됨):

1. 실제 작업을 수락·기록한 A3가 `request_assignment_check(execution)`을 호출한다.
   `/ax/<robot_id>/executor/assignment_check/request`를 발행하고 같은 prefix의 `/response`를 받는다.
   D4 응답은 A3가 생성한 `a_session_id`를 그대로 돌려줘야 한다. 실행 중에는 계약 주기로 재확인한다.
2. 확인된 배정에서 실제로 수락된 C4 Goal UUID를 `authority.activate_goal(execution, goal_id)`로 등록한다.
   로컬 후퇴는 `authority.activate_goal(execution, local_task_kind=6)`이다.
3. A3 lease 발급기가 세대 영속 기록·재동기화 검사를 마친 뒤
   `authority.set_lease(execution_id, goal_id, generation, deadline)`으로 BOOTTIME 기한을 등록한다.
   기한은 현재 배정 기한과 1.5초 상한 이내여야 한다. 만료·철회된 세대는 갱신할 수 없다.
4. 취소 시 `authority.revoke(...)`를 먼저 호출한 뒤 철회 Topic·Action cancel을 보낸다.
   하위 종료 시 `authority.finish_goal(...)`, 배정 무효화 시 `authority.invalidate_assignment()`을 호출한다.

**구현 범위:** 네 가지 명령 검사와 D4 응답 연결, lease FIRST/RENEW/grant/revoke Topic
발급기·영속 세대·재동기화 절차·manipulation dispatcher 연결을 구현했다.
모의 `CONFIRM_LOAD`는 위 API로 운영 권한을 만들지 않으므로, 노드를 실행하는 것만으로
실제 명령이 허용되지 않는다. 이것을 피하려고 운영에서 `dev_allow`로 바꾸지 않는다.

검증 (테스트는 모두 `tools/tests/`):

```bash
python3 tools/tests/test_a3_runtime_authority.py
# ROS Jazzy와 빌드된 ax_interfaces 환경을 source한 뒤:
python3 tools/tests/test_a3_runtime_authority_ros.py
```

### W2 팀 코드 연결: 배정 재확인과 종료 정리

실제 작업 dispatcher는 단발 `request_assignment_check` 대신
`start_task_authority(execution)`으로 작업을 등록한다. `AssignmentMonitor`가 최초 요청과
0.5초 주기의 재확인을 수행한다. ROS sim time이 멈춰도 STEADY 타이머·BOOTTIME 권한 기한을 사용한다.
배정이 확인되기 전에는 Goal 활성화·명령 실행을 허용하지 않는다.

작업 취소·종료 시 `stop_task_authority(execution_id)`를 호출해 배정 권한을 먼저 무효화하고
재확인을 중단한다. 다른 실행 ID의 늦은 종료 알림은 현재 작업을 지우지 않는다.
물리 Goal의 철회·Action 취소·실제 정지 확인은 별도로 수행하며, 실제 하위 종료 후
`authority.finish_goal(...)`로 해당 Goal을 정리해야 한다. 재확인 중단 자체는 물리 정지 완료가 아니다.

D4 단절·호스트 절전으로 배정 기한이 지나면 기존 Goal의 권한은 철회로 고정한다.
D4 응답이 복구돼도 이전 Goal을 되살리지 않는다. 실제 상태 확인과 별도 복구 절차가 필요하다.
모의 CONFIRM_LOAD는 이 API를 자동 호출하지 않는다.

현재 요청·A 세션에 대응하고 순번이 새로운 D4의 `valid=false` 응답은,
응답의 현재 배정 세대가 요청 때와 달라도 기존 권한을 즉시 무효화한다.
대기 중이던 다른 응답도 정리해 지연된 허용 응답이 거절을 뒤집지 못하게 한다.
반면 다른 요청·이전 A 세션·오래된 순번은 무시하며, `valid=true`는 요청 세대가 일치해야 한다.

배정 확인의 대기 요청은 최대 2초 동안만 메모리에 두고, 동시 대기는 64개로 제한한다.
정상 응답을 처리한 요청은 즉시 대기 목록에서 제거한다. 최초 요청 시각·중복 ID 이력은
Python 사전에 계속 쌓지 않고 세션 전용 임시 SQLite에 보관한다(페이지 캐시 256 KiB).
이력 파일은 작업 종료가 아니라 노드 종료/객체 정리 때 삭제한다. 실행 중 이력의 디스크 사용량은
요청 수에 따라 증가하지만 Python 요청 사전은 누적되지 않는다. 정리된 ID를 다시 사용해도
최초 발신 시각을 바꾸거나 배정 권한을 되살릴 수 없다. 노드 재시작 시 A 세션도 바뀐다.

현재 팀 A4 `protected_arm_server.cpp`는 같은 서비스에 `ACCEPT`·`CONTINUE`를 보낸다.
첫 허용 응답에는 수락 기록 ID를, CONTINUE에는 기존 수락을 전제로 한 허용 기간을 제공한다.
승연님 A4·D4 코드는 수정하지 않았다. D4는 아직 상태 수신 골격이므로 배정 응답 시험에는
테스트 안의 모의 D4를 사용했다. A4 C++ 서버·Gazebo 물리 정지까지의 통합 통과를 뜻하지 않는다.

테스트 파일은 앞으로도 모두 저장소의 `tools/tests/`에 둔다.

```bash
python3 tools/tests/test_a3_assignment_monitor.py
python3 tools/tests/test_a3_assignment_history.py
python3 tools/tests/test_a3_d4_handoff_ros.py
python3 tools/tests/test_additional_review_regressions.py
```

### 기존 개발 정책 서버

A4(`ProtectedArmTrajectory`)·A2(`ToolCommand`)를 개발할 때 상대 A3로 `lease_check`를 띄운다.
**개발 정책 서버이므로 응답은 운영 lease 판정이 아니다.** 허용을 받아도 실제 lease·세대·배정이 유효하다는 뜻은 아니다.

```bash
ros2 run ax_task_executor lease_check --ros-args -p robot_id:=robot_1 -p policy:=dev_allow   # 허용 경로 시험
ros2 run ax_task_executor lease_check --ros-args -p robot_id:=robot_1                        # 기본 dev_deny: 거절 경로 시험
```

서비스는 `/ax/<robot_id>/executor/lease/check_command`(`ax_interfaces/srv/CheckCommandLease`)다. 요청 필드 예:

| 필드 | C 조작 (`AUTH_C_MANIPULATION`, A2·A4) | A3 로컬 후퇴 (`AUTH_A3_LOCAL_TASK`, A4만) |
|---|---|---|
| `request_id` | 확인 요청마다 새 ID. 재전송은 같은 ID | 같음 |
| `robot_id` | 서버의 `robot_id`와 같아야 함 | 같음 |
| `execution_id` | 받은 `ManipulateObject` 실행 ID 그대로 | A3가 보낸 `ExecuteLocalTask` 실행 ID |
| `goal_id` | 부모 `ManipulateObject` Goal UUID(소문자 16진수 32자) 그대로 | 빈 문자열 |
| `lease_generation` | 받은 값 그대로(> 0) | 0 |
| `local_task_kind` | 0 | `ExecuteLocalTask.Goal.RETRACT_ARM` |
| `phase` | `ACCEPT`(새 명령) 또는 `CONTINUE`(진행 중) | 같음 |
| `command_source` | `SOURCE_A2_TOOL` 또는 `SOURCE_A4_ARM` | `SOURCE_A4_ARM`만 |
| `command_id` | 물리 명령 ID(`ToolCommand.request_id`·`ProtectedArmTrajectory.request_id`) | 같음 |
| `command_digest` | 명령 인자의 SHA-256 소문자 16진수 64자 | 같음 |

- digest를 만드는 방식은 클라이언트가 정한다. 같은 `command_id`에는 항상 같은 값을 보내야 한다.
  예: A2 `suction_tool_node.command_digest`는 `robot_id|execution_id|goal_id|object_id|lease_generation|command`의 SHA-256이다.
- 응답 해석
  - `allowed=false`, 무응답, 기한 경과 중 하나라도 해당하면 명령을 실행하지 않는다.
  - `reason_code`는 거절 사유다(`AUTHORITY_INVALID`·`DUPLICATE_REQUEST`·`LEASE_EXPIRED`·`A3_RECORD_FAILED` 등).
    개발 정책 허용은 `DEV_POLICY_ALLOW`이고, 운영 A3 허용은 빈 문자열이다(계약 5.2절).
  - `accept_record_id`는 ACCEPT 허용일 때만 있다. 개발 정책은 `devpolicy-`로 시작한다.
  - `valid_for_s`: 허용 기한은 **요청을 처음 보낸 시각 `t_first`(CLOCK_BOOTTIME) + `valid_for_s`**다.
    응답을 받은 시각부터 세지 않는다. 기한이 지나면 새 `request_id`로 다시 확인한다.
  - `CONTINUE`는 그 `command_id`를 ACCEPT로 허용받은 뒤에만 허용된다.
- 기록은 `${ROS_HOME:-~/.ros}/ax_task_executor/<robot_id>/lease_checks.sqlite3`에 계속 남는다.
  예전 `request_id`·`command_id`를 다시 쓰면 예전 응답·수락 기록이 돌아온다.
  시험마다 새 ID를 쓰고, 새로 시작하려면 `-p lease_db:=<다른 경로>`를 지정한다.

## 모의 통과와 운영 완료의 구분 · 다음 작업 (미구현·예정)

2026-11-17의 배정·lease 검증 범위, 실제 D4 연결의 선행 조건과 기록 양식은
[B3/A3 공동 검증 기록](../../docs/guides/KIM_B3_A3_VALIDATION_2026-11-17.md)을 본다.
현재 모의·함수 시험 결과를 실제 D4 배정 승인 완료로 기록하지 않는다.

이 패키지의 모의 실행기와 lease 서버를 통과해도 운영 기능이 완료된 것은 아니다.
현재 모의 실행기는 `CONFIRM_LOAD`만 받고, 결과는 시험 입력(`mock_load`)이다.

| 운영 작업 종류 | 현재 | 연결할 하위 대상(예정) |
|---|---|---|
| `LOCK_HANDOFF` | 조건부 확인 구현(`enable_handoff_checks=true`) | 현재 D2 인계·D4 배정과 실제 A4 STOPPED·HANDOFF_LOCK 확인 |
| `UNLOCK_HANDOFF` | 조건부 해제 전 확인 구현(`enable_handoff_checks=true`) | A4 정차·잠금과 조작 측 후퇴·해제, 운송 측 현재 적재와 같은 인계의 확인 이력 |
| `PICK_AND_STOW`·`UNLOAD_AND_PLACE` | A3 조건부 실행 경로 구현. 기본 비활성(`enable_pick_and_place=false`) | C4 `ManipulateObject`(`/ax/<robot_id>/manipulation/execute`), lease, 물체별 보유·해제 관측 |
| `RETRACT_ARM` | 조건부 구현. 기본 비활성(`enable_retract_arm=false`), 아래 2026-12-06 절 참고 | A4 `ProtectedArmTrajectory`(`/ax/<robot_id>/arm/execute_trajectory`, `AUTH_A3_LOCAL_TASK`), `joint_states`로 완료 확인 |
| `CONFIRM_LOAD` | 조건부 STOWED·EMPTY 확인 구현. 기본은 기존 모의 실행 | 최신 유효 `load/state` 및 자기 A4 정차·잠금 확인 |
| 배정 확인 | A3 요청·응답 대조·주기 확인·만료 및 오류 무효화 구현. `with_d4:=true`일 때 D4 publisher를 연결하되, 개발 `/ax/dev` 입력은 운영 권한으로 간주하지 않음 | D4 `assignment_check/request·response` heartbeat 및 D2 운영 `/ax/fleet/tasks` |

`team_handoff.launch.py enable_pick_and_place:=true`로 AX1의 실행 경로를 열 수 있다.
신선한 D2 인계 상태, D4 배정 확인, PICK·PLACE 실행 ID에 위임된 예산이 모두 필요하다.
A3는 각 하위 실행을 원장에 기록하고 C4에 전달한다. C4 성공과 새 보유 상태를 확인해야
다음 단계로 진행하며, PLACE 뒤 해제 상태를 확인해야 A3가 성공을 보고한다.
이 작업 결과는 A3 조작 완료를 뜻한다. 전체 운반 완료에는 D2의 실제 작업 연결,
운송 로봇의 적재 확인과 인계 잠금·해제, 실제 팔 후퇴 증거가 필요하다.

Gazebo의 AX2 적재 시험에서는 `sim_cargo_geometry_file:=<JSON>`을 지정한다. 파일은
정확한 Gazebo 모델 이름을 충돌 상자의 XYZ 길이(m)에 매핑한다. 예를 들어
`{"sample_fit_medium_01":[0.2,0.2,0.2]}`를 사용한다. D2 작업 목록의 지정 물체가
적재판에 접촉하고, Gazebo 자세와 `cargo_link` 변환으로 계산한 상자가 적재 영역 안에
있을 때 `/ax/<robot_id>/load/state`에 `STOWED`를 발행한다. 증거가 없으면
`UNKNOWN`을 발행한다. `sim_complete_cargo_geometry:=true`는 시험 월드의 전체 이동 가능
화물이 파일에 들어 있을 때 지정한다. 이 조건에서는 모든 상자의 최신 위치가 적재 영역
바깥이면 Gazebo 위치를 근거로 `EMPTY`를 발행한다. 접촉 메시지 중단으로 비움을 판정하지 않는다.

`arm_retraction_profiles_file:=<JSON>`에는 승인된 로봇별 `names`, `positions`,
`approved: true`와 선택 `tolerance`를 지정한다. 같은 파일을 D2에 넘기면 두 노드가
동일한 관절 목표와 유효성 조건을 사용한다. 해제 확인 결과를 받아 `transfer_state`를
변경하는 주체는 D2다.

테스트 내 **모의 D4는 구현되어 있다**(`tools/tests/test_a3_d4_handoff_ros.py`).
A3 요청에 모의 응답을 보내 배정 확인·응답 단절·만료 경로를 검사하며, D4 실제 원장 응답을 대신하지 않는다.
A4 형식의 lease 클라이언트 요청도 시험하지만 실제 C4·A4·D4 전체 노드의 종단 실행 완료를 뜻하지 않는다.
현재 담당 ROS 연결 시험은 사용자 결정으로 기록한 기본 domain 10~19에서 예약·충돌 검사 후 실행한다.
기존 24개 중 ROS 없는 7개는 별도 파일로 분리했다. 전체 실행은
`python3 tools/tests/run_kim_domain_checks.py`이며 자세한 범위와 제한은
`docs/guides/KIM_ROS_TEST_DOMAINS.md`를 참고한다.

### 초기 모의 대기의 선행 정리

`status_contract.make_unassigned_mock_idle`은 실행 정보 전체가 비어 있는 초기 MOCK_IDLE을
생성한다. 실제 초기 게시에 연결했으며 가짜 작업 ID나 성공 결과를 만들지 않는다.
`is_unassigned_mock_idle`은 일부 실행 정보가 남은 메시지를 단순 대기로 분류하지 않도록 검사한다.
이는 로봇 가용성·배정 해제·실행 권한 판정이 아니다. 현재 로컬 D4 검증은 형식 검사 뒤 정확한 초기
모의 대기를 구분하고, 원장은 UNKNOWN으로 반환해 기존 작업 기록을 보존한다. 함수 직접 연결은
통과했으며 담당자 검토와 실제 ROS 연결은 남아 있다. 적용 범위와 시험 기준은
[초기 모의 대기 인계 초안](../../docs/guides/A3_D4_IDLE_HANDOFF_PROPOSAL.md)을 따른다.

### 저장소 반영 상태 (2026-11-14 기준)

담당자 점검표의 A3 지연·메시지 인계에 대한 현재 재확인 결과는
[김성민 담당 후속 검증](../../docs/guides/KIM_VALIDATION_STATUS_2026-11-14.md)을 본다.
이번 개발 정책 측정의 p99 통과를 실제 운영 배정·Gazebo 전체 부하의 지연 보장으로 해석하지 않는다.
추가 다회차 계측과 저장소·잠금 대기 분석은
[A3 지연 원인 조사](../../docs/guides/A3_LEASE_LATENCY_INVESTIGATION_2026-11-14.md)를 본다.
과거 초과 원인 확정과 운영 코드 수정은 아직 완료되지 않았다.

기존 작업은 GK 커밋 `1cda53d`로 업로드했고, [PR #58](https://github.com/didgustmd23/ax-ws/pull/58)을
통해 main에 반영했다(main 병합 커밋 `5ebbeae`). PR #56 반영 후 #57에서 되돌리고 #58에서 다시 반영한 이력이다.
그 이후의 D3 정책 미합의 보류, C3 만료 후보 공간 회수·재수신 방어, B3 승인 전 검증 보완,
A3/D4 초기 대기 처리와 검토 문서는 2026-11-14 후속 변경으로 구분한다. PR #58에 모두 들어 있다고
해석하지 않는다. 각 후속 변경의 반영 여부는 해당 커밋과 main 대상 PR 이력으로 확인한다.
앞으로도 main에 직접 push하지 않고 작업 브랜치의 변경을 PR로 제출한다.

## 2026-11-27 C4 lease 연결

통합 `local_task_executor`의 `policy:=operational`에서 다음 EVENT(depth 50) 경로를 제공한다.
단독 개발 `lease_check` 서버나 dev_allow는 실제 C4 lease 발급기로 사용하지 않는다.

| 경로 | 내 A3 역할 |
|---|---|
| `/ax/<robot_id>/manipulation/lease/request` | C4 ExecutionLeaseRequest 구독 |
| `/ax/<robot_id>/manipulation/lease/grant` | ExecutionLeaseGrant 발행 |
| `/ax/<robot_id>/manipulation/lease/revoke` | ExecutionLeaseRevoke 발행 |
| `/ax/<robot_id>/executor/lease/check_command` | A2/A4 실제 명령 수락 전 확인 |

토픽과 서비스는 같은 RuntimeAuthority와 `lease_checks.sqlite3`를 사용한다.
`lease_protocol.py`가 세대·응답·철회 이력을 영속 기록하고 `lease_topics.py`가 ROS에 연결한다.
execution_id·부모 goal_id·lease_generation은 요청→grant→명령 확인→revoke 사이에서 보존한다.

발급에는 확인된 배정, A3 내부에 등록된 활성 ManipulateObject UUID, 해당 실행 ID를 허용하는
GRASP_ATTEMPT 예산이 필요하다. 외부 lease 요청으로 이 근거를 생성하지 않는다.
실제 dispatcher는 기록·배정 확인 후 `register_manipulation_goal(execution, goal_id, budgets)`를
호출하고 하위 Action 종료를 확인하면 `finish_manipulation_goal(execution_id, goal_id)`로 닫아야 한다.
현재 모의 CONFIRM_LOAD가 실제 조작 dispatcher로 바뀐 것은 아니다. D4 실제 승인 연결도 별도다.

- FIRST는 마지막 세대+1, RENEW는 현재 미만료·미철회 세대만 갱신한다.
- 수명은 1.5초·배정 남은 시간·예산 남은 시간 중 최솟값 이하이며 CLOCK_BOOTTIME을 쓴다.
- 같은 request_id는 저장된 응답을 재사용하고, 내용 지문이 다르면 DUPLICATE_REQUEST다.
  거절도 저장하며 재전송으로 기한·세대를 늘리지 않는다.
- 재동기화는 이전 세대를 원장에서 차단하고 서비스의 ACCEPT 수락 기록을 검사한다.
  기록이 있거나 확인할 수 없으면 LEASE_RESYNC_UNCERTAIN이며 새 세대를 주지 않는다.
  같은 Goal을 유지하는 재동기화와 Action 자체를 끝내는 명시적 철회는 구분한다.
- 명시적 철회·배정 상실은 서비스 권한을 먼저 막고 revoke와 정확한 부모 UUID의 Action cancel을
  요청한다. cancel 요청 자체를 실제 정지·CANCELED 완료로 처리하지 않는다.
- SQLite 장애는 새 발급을 차단한다. 타이머·발행 예외가 spin 밖으로 전파되지 않게 한다.

검증은 실제 SQLite·동시 요청·만료·갱신·철회·재시작과 원본 C4의 `_request_lease` 함수가 실제
DDS로 보낸 요청을 포함한다. 정상 grant와 동일 권한의 서비스 허용, 미등록·철회·만료 거절을
확인한다. 배정 응답·활성 Goal·예산은 시험에서 주입한 근거이므로 실제 운영 발급 완료는 아니다.

별도 원본 C4 Action 수락 재현에서는 `manipulate_object_server.py:192`의
`GoalResponse.ACCEPT_AND_EXECUTE`가 ROS Python에 없어 AttributeError가 발생했다.
상대 소스는 수정하지 않았다. 이 오류가 해결돼도 현재 live 경로는 궤적 공급자가 없어
TRAJECTORY_UNAVAILABLE로 lease 요청 전에 끝난다. 토픽 연결 통과와 C4 물리 조작 완료를 혼동하지 않는다.


## Q8: ARM_RETRACTED 생산자와 현재 구현 범위 (2026-11-27)

**계약상 완료 판정 담당은 A3다.** D2가 ExecuteLocalTask의 RETRACT_ARM을 A3에 보내고,
A3가 AUTH_A3_LOCAL_TASK로 A4의 ProtectedArmTrajectory를 호출한다.
A4는 팔 구동·보호와 실제 정지 관측을 담당한다. A4 Action 성공이나 STOPPED만으로
후퇴 자세에 도달했다고 판단하지 않는다. 최종 A3 성공은 실제 joint_states의 자세와
팔 정지를 확인한 다음이어야 한다(계약 5.1·5.2, D-06).

| 구분 | 경로 | 타입 및 현재 상태 |
|---|---|---|
| D2 → A3 작업 요청·결과 | `/ax/<robot_id>/executor/execute_local_task` | `ax_interfaces/action/ExecuteLocalTask`. **승인 프로필과 실제 배정 확인이 갖춰진 경우에만 조건부 수락·실행** |
| A3 → A4 후퇴 명령·결과 | `/ax/<robot_id>/arm/execute_trajectory` | `ax_interfaces/action/ProtectedArmTrajectory`. A3 조건부 후퇴 dispatcher 구현. 실제 승인 자세·Gazebo 검증은 별도 필요 |
| 실제 관절 피드백 → A3 | `/ax/<robot_id>/joint_states` | `sensor_msgs/msg/JointState`, SENSOR QoS. 이번에 A3 구독과 내부 판정기를 추가 |
| A4 실제 정지 관측 | `/ax/<robot_id>/safety/actuation_state` | `ax_interfaces/msg/ActuationState`, 후퇴 자세 확인을 대신하지 않음 |
| A3 → D2 독립 ARM_RETRACTED 관측 | **미정·미발행** | 공통 계약에 전용 Topic·메시지 타입이 없음. D2 live ARM_RETRACTED 어댑터도 아직 없음 |

이번 추가 모듈은 `arm_retraction.py`이며 `LocalTaskExecutor.arm_retraction_evidence()`로
내부 상태 RETRACTED / NOT_RETRACTED / UNKNOWN과 진단 사유를 읽는다.
이 이름과 사유는 공통 ResultStatus 코드나 외부 메시지 enum을 추가한 것이 아니다.
이 함수만으로 작업 성공·주행 허가·인계 잠금 해제를 만들지 않는다.

핵심 조건은 승인된 필수 관절 전체의 위치가 허용 오차 이내이고,
실측 velocity가 모두 0.01 rad/s 이하인 표본이 ROS 시각으로 0.5초 이상 연속되는 것이다.
누락·중복 관절, 속도 미제공, NaN, 미래·역순 stamp는 UNKNOWN으로 돌리고 연속 구간을 초기화한다.
표본/수신 간격 0.3초 초과와 피드백 만료도 완료 근거를 무효화한다.
0.3초 freshness와 위치 오차 기본 0.02rad는 **A3 내부 초기 설정**이며 공통 계약 확정값이 아니다.

기본 `retraction_pose_approved=false`이며 목표 관절값을 임의로 정하지 않았다.
모델 담당자가 검증한 관절 이름·목표값을 `retraction_joint_names`,
`retraction_joint_positions`에 설정하고 위치 허용 오차를 검토해야 한다.
시험에서 쓰는 arm_joint=0.4는 합성 입력이며 실제 로봇 자세 승인값이 아니다.

완료하려면 A1 담당자와 승인 후퇴 자세·관절 목록·오차를, A4 담당자와 보호 궤적·구동 조건을,
D2 담당자와 Action 결과 이후 독립 관측이 필요한지 및 필요시 Topic·타입·출처·만료 규칙을
확정해야 한다. 아래 조건부 구현의 운영 승인·실측 검증이 완료되기 전에는 RETRACT_ARM을
계속 거절한다. 상대 소스나 공통 인터페이스를 임의 변경하지 않았다.

## Q9·Q10: 지원 작업 순서와 실제 적재 전환 조건 (2026-11-27)

### Q9 지원 일정 — 날짜 미확정, 다음은 A3 측 제안 순서

현재 실행 가능한 작업은 CONFIRM_LOAD의 모의 시험뿐이다. operational lease 정책을 켜도
로컬 작업 Action이 실제 작업으로 전환되는 것은 아니다. 아래 작업은 아직 수락하지 않는다.

| 제안 단계 | 작업 | 지원을 열기 전에 필요한 조건 |
|---|---|---|
| 1 — 병렬 기반 작업 | 실제 적재 판정·확인 | 승인된 cargo_link 영역과 물체 식별, 실제 위치·접촉 입력, 시간·만료·상실 시험. 현재 모의 CONFIRM_LOAD와 분리 |
| 1 — 병렬 기반 작업 | LOCK_HANDOFF / UNLOCK_HANDOFF | D2와 상대 로봇·실행 배정 대조, 실제 정지와 자기 측 잠금 조건, A4가 소비하는 인계 상태 연결. 해제 시 만료·위험·취소 시험 |
| 2 | RETRACT_ARM | A1 승인 후퇴 자세, A4 보호 궤적·구동 조건, A3 실행 기록·전송·취소와 실제 관절 판정 연결. Q8 관절 판정기는 기반만 준비됨 |
| 3 | PICK_AND_STOW | 실제 C4 Action 경로, D4 배정, 부모 Goal·예산·lease 연결, C 후보·궤적 공급. PLACE 결과와 RELEASED 확인, 실패·부분 완료·취소 처리 |
| 3 이후 | UNLOAD_AND_PLACE | 앞선 조작 경로 + 적재 물체 재관측, cargo_link TF, 등록 목적지 pose·revision, 실제 해제 확인 |

이 표는 담당자가 합의한 완료 날짜나 확정된 주차 일정이 아니다. A3는 준비된 기반부터 병렬로
개발할 수 있지만, 각 조건이 충족되고 통합 시험이 통과한 작업만 개별적으로 수락을 연다.
조작 후 팔 후퇴는 위 조작 작업에 포함시키지 않고 D2가 별도의 RETRACT_ARM을 보내야 한다.
현재 C4 Action 수락 오류 및 live 궤적 공급 부재도 선행 확인 대상이다(앞의 C4 lease 연결 절).

### Q10 실제 LoadState — 아직 전환되지 않음

현재 A3에는 Gazebo 객체 위치·접촉을 받아 실제 적재를 판정하는 생산자가 없다.
CONFIRM_LOAD의 Result.load_state는 mock_load 시험 입력이며, /a3_mock/... 표시도 실측이 아니다.
실제 `/ax/<robot_id>/load/state` 발행과 실제 CONFIRM_LOAD 연결을 완료한 날짜는 아직 없다.

외부 메시지 타입은 이미 `ax_interfaces/msg/LoadState`로 정의돼 있다.

| 필드 | 소비자가 구분해야 할 의미 |
|---|---|
| source=SOURCE_UNKNOWN(0) | 출처 불명. 모의 전용 enum이 아니며 실제 관측으로 인정하지 않음 |
| source=SOURCE_SENSOR(1) | 실제 센서 근거 |
| source=SOURCE_GROUND_TRUTH(2) | 설계가 허용한 적재 영역 판정용 Gazebo 객체 위치 근거. 일반 실물 센서와 구분 |
| source=SOURCE_COMBINED(3) | 센서와 정답 기반 근거를 실제 결합 |
| meta.valid | 유효성. false인 값은 STOWED여도 성공 근거가 아님 |
| meta.source_id / source_session_id / revision | 생산자 식별·재시작·역순 방어. 이름만 실제처럼 바꾸는 것은 전환이 아님 |
| meta.header.stamp | ROS 시각의 최신 판정 시각. 계약 적재 상태 만료 0.5초 검사 |
| robot_id / object_id | 현재 운송 로봇·대상 물체와 일치하는지 검사 |
| state / contact / in_zone | 상태와 접촉·영역 근거를 함께 해석. false 하나로 EMPTY를 추정하지 않음 |

중요: ExecuteLocalTask.Result의 load_state는 정수 상태만 있고 source나 StateMeta가 없다.
따라서 D2는 모의 Action 성공만으로 실제 적재를 인정하면 안 된다. 실제 전환 시에도 Action 결과와
현재 작업에 맞는 최신의 유효한 LoadState 관측을 대조해야 한다. LoadState에 execution_id 필드는
없으므로 임의 필드를 추가하지 않고 D2의 현재 배정·로봇·물체 문맥과 함께 검사한다.

전환 조건은 다음과 같다.
1. A1의 적재함 frame·허용 영역 치수와 대상 물체 식별/형상을 확정한다.
2. Gazebo 객체 위치를 같은 시각의 cargo_link 기준으로 변환하고 접촉·지지 근거를 연결한다.
   객체 중심 위치만으로 STOWED나 적재함 전체 EMPTY를 확정하지 않는다.
3. D-08을 지킨다. 접촉이 끊겨도 영역 안이면 UNKNOWN, 접촉 끊김 1.0초 이상과 영역 이탈이
   함께 확인돼야 LOST다. 입력 누락·모순·만료는 UNKNOWN이며 EMPTY로 대체하지 않는다.
4. 10Hz 판정·발행, 상태 변경 revision·재시작 session·stamp·만료를 시험하고,
   STOWED/EMPTY/UNKNOWN/LOST를 D2 및 상대 A4와 실제 ROS/Gazebo로 검증한다.
5. 그 근거가 확보된 생산자에만 해당 source와 meta.valid=true를 적용하고 실제 CONFIRM_LOAD를 연결한다.

Gazebo 정답 위치의 예외는 적재 영역 판정에 한정하며 C의 물체 관측·후보·집기 목표에 재사용하지 않는다.
D2 live LOAD 수락과 상대 A4 적용은 각 담당자가 연동 결과를 확인한 뒤 열어야 한다.
이번 변경은 지원 범위를 명시하는 A3 주석·가드·시험·문서 정리이며 실제 적재 생산자 구현 완료가 아니다.

## Q11: D-13 외부 사유 코드 일괄 제안에 대한 A3 의견 (2026-11-27)

**A3 의견: 외부 노출 코드만 추려 한 번에 제안하는 방식에 찬성한다.**
이것은 김성민 담당 범위의 검토 의견이며, 전원 합의나 D-13 승인 완료를 뜻하지 않는다.
D2 README 및 구현은 읽기만 했고 공통 계약·상대 코드는 바꾸지 않았다.

### 분류와 반영 시점

- 내부 로그·예외·설정 검사·원장 안에서만 쓰이는 코드는 내부 이름으로 유지할 수 있다.
  이름이 HOLD_*인지가 아니라 실제로 어느 필드로 누구에게 전달되는지를 기준으로 분류한다.
- ResultStatus.error_code, StateMeta.validity_reason뿐 아니라 Service 응답의 reason_code,
  공유 상태·실패 사건에 실리는 기계 판독 사유도 외부 코드 후보에 포함한다.
  A4 구동 block_reasons는 D-12와의 관계도 함께 검토하며 D-13으로 무조건 옮기지 않는다.
- 내부 예외 문자열을 외부 error_code로 그대로 보내지 않는다. 외부 이름은 의미·처리 방법을
  정하고 원래 내부 상세는 로그/detail에 남긴다. 안전 판단용 의미를 자유문장에만 숨기지 않는다.
- 운영 이름 연결 시 일괄 반영하되, 소비자가 의존하기 시작하기 전에 목록 검토를 끝내야 한다.
  개발 모드라도 이미 공유 Topic/응답에 코드가 나간다면 지금 후보 목록에 표시한다.
  valid=false 메시지의 validity_reason도 외부 노출이다. 운영 이름을 붙이는 시점까지 누락하지 않는다.
- 접두사 전체를 한 줄로 승인하지 말고 정확한 코드별로 정의한다. 기존 코드로 대응 가능하면
  의미 손실 여부를 검토하며, 다른 실패·보류·설정 오류를 한 코드로 뭉개지 않는다.

### D2 예시 코드에 대한 검토 기준 — 확정 매핑 아님

| 내부 코드 예시 | 현재 문서의 의미 | 외부화할 경우 필요한 검토 |
|---|---|---|
| HOLD_SOURCE_EMPTY 등 HOLD_* | C4 hold 입력의 출처 누락 등 형식 검사. HOLD_* 전체가 같은 뜻은 아님 | 코드별 원인·노출 필드. 입력 거절이지 실제 물체 상실·보류 해제라는 뜻이 아님 |
| PROVENANCE_REJECTED | 현재 모드/관측 종류에서 해당 LIVE·MOCK 또는 정답 기반 출처를 허용하지 않음 | A3 source enum과 D2 provenance는 다름. 출처 정책 위반과 센서 만료·물리 상실을 구분 |
| LIVE_KIND_NOT_OPENABLE | 아직 live 수락을 열 수 없는 종류를 설정함 | 설정 단계 거절인지 실행 결과인지 명시. 실제 작업 실패로 임의 변환하지 않음 |
| STORE_MODE_MISMATCH | 원장의 mode/live_kinds와 현재 runtime 설정이 불일치 | 실행 전 거절 및 운영자 확인. 원장 삭제·모드 변경·자동 재시도 지시로 해석하지 않음 |

같은 코드 이름이 여러 발생 조건에서 쓰이면 조건별 외부 의미와 소비자 행동이 동일한지도 확인한다.
기존 D-13에 비슷한 이름이 있다는 이유만으로 AUTHORITY_INVALID·LOAD_UNKNOWN 등으로 자동 매핑하지 않는다.

### 한 번에 제안할 항목

코드별로 다음을 한 줄씩 제출하면 A3 쪽 연결 검토가 가능하다.
`내부 코드 / 외부 제안 이름(기존 유지 또는 매핑) / 발생 조건 / 발행자 / Topic·Service·Action와 필드 /
소비자 / invalid·거절·실패·보류 구분 / 소비자 차단·복구 행동 / 재시도 허용 여부·필요 근거 /
기존 코드와 차이 / 재현 시험 / 제안·검토·승인 상태`.

권장 절차는 D2 후보 표 작성 → 영향받는 담당자 확인 → D-13 문서 PR → 코드·문서·시험의
매핑 동시 검토 → 합의된 항목만 병합 → 해당 소비자와 통합 시험 → 운영 연결 순서다.
안전 관련 코드에서는 코드 추가가 재시도·잠금 해제·주행 허가를 새로 허용하는 근거가 되지 않는다.
미지의 코드·모순·만료에 대한 처리는 불명/보류와 기존 차단 유지 쪽으로 명시한다.

### 의견 수렴 기한 제안 — 팀 확정 기한 아님

- **1차 의견: 2026-11-30(월) 18:00, 한국 시간까지**를 제안한다.
- 운영 이름 연결/통합 시험이 그보다 빠르면 그 전에 영향 담당자의 검토를 완료해야 한다.
- 1차 기한 후 D2가 반영 표를 갱신하고 최종 확인 일정을 잡는다. 검토량이 많으면 일정을 다시 합의한다.
- 회신이 없다고 동의로 처리하지 않는다. 안전 판단에 영향 있는 미합의 항목은 운영 연결을 보류한다.
- 이 문서만 작성했으며 팀원에게 메시지를 보내거나 회신·승인을 받지는 않았다.

이번 A3 변경은 내부 후퇴 reason과 외부 lease reason_code·MOCK_ONLY 주석 및 검토 절차 정리뿐이다.
코드 이름·반환 값·동작은 바꾸지 않았으며, D2 코드가 D-13에 이미 반영됐다는 뜻도 아니다.

## A3 철회·취소 전달 보완 (2026-11-27)

취소 서비스 미준비로 뒤 Goal의 철회 발행이 막히거나, 비동기 취소 실패를 잃던 경로를 수정했다.
`lease_topics.py`의 대기 항목은 실행 ID·부모 Goal UUID·lease 세대로 구분한다.

- 먼저 모든 항목의 revoke를 각각 발행한다. 한 항목의 발행 실패나 cancel 서비스 미준비 때문에
  나머지 항목의 철회 발행을 중단하지 않는다. 발행 실패 항목은 다음 타이머에서 다시 시도한다.
- revoke 발행과 Action cancel 응답을 독립적으로 추적한다. 진행 중 Future가 있으면 중복 취소를
  보내지 않으며, 전송 예외·Future 예외·취소 거절은 대기 상태를 남긴다.
- 실패 재시도 간격은 0.5초부터 최대 5초까지 늘린다. 응답이 1초 동안 없으면 이전 Future를
  분리하고 다시 시도하며, 늦게 온 이전 응답이 새 시도를 제거하지 못하게 한다.
- 정확한 부모 UUID만 취소한다. 취소 응답 수신은 실제 정지나 상위 작업 CANCELED 확인이 아니다.
- 노드 종료 시 타이머·대기 Future를 정리하고, 종료 후 늦은 응답으로 재전송하지 않는다.

재현 시험은 `tools/tests/test_a3_lease_cancel_delivery.py`에 11개 추가했다.
서비스 복구, 비동기 예외·거절·응답 없음, 뒤 Goal 발행, 발행 실패, 늦은 응답, 동시 flush,
중복 이벤트, 재시도 간격과 종료 정리를 검사한다.

최초 검증은 자동 승인 검토 사용량 한도로 보류됐으나, 이후 취소 전달 11개와 lease 프로토콜 14개가 통과했다.
GitHub 반영 전 재검증에서도 스타일·회귀 검사 총 122개가 통과했다. 아래 명령으로 재확인할 수 있다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/freem/ax_main_install/setup.bash
python3 -m pytest tools/tests/test_a3_lease_cancel_delivery.py tools/tests/test_a3_lease_protocol.py -q
python3 -m pytest tools/tests/test_a3_c4_lease_topics_ros.py -q \
  --deselect=tools/tests/test_a3_c4_lease_topics_ros.py::C4LeaseTopicTests::test_original_c4_accepts_supported_action_goal
python3 -m pytest tools/tests/test_a3_local_task_executor.py -q
```

제외한 C4 Action 수락 오류는 상대 코드의 알려진 별도 문제이며 해결됐다는 뜻이 아니다.
이 수정으로 외부 메시지 필드·코드명·허가 정책을 바꾸지 않았다. 상대 소스는 수정하지 않았다.

## 2026-12-06 최신 D2/C4 연결 확인

B2 revision 3에 맞춰 내 팀 launch의 B3 기본 map_revision을 3으로 변경했다.
A3 작업 Action을 실제 구현한 것은 아니며 기존 CONFIRM_LOAD 모의 범위는 유지한다.
최신 C4는 GoalResponse.ACCEPT를 사용하므로 앞 절에 기록한 2026-11-27 수락 상수 오류는 현재 재현되지 않는다.
원본 C4의 lease 요청·갱신·철회와 A2 명령 확인 연결을 최신 코드로 재검사했다.
실제 C4 궤적 공급과 D4 배정 dispatcher는 여전히 별도다.

새 D2 d2_live_dev는 ACTUATION/NAVIGATION만 live이며 LOCAL_TASK는 모의다.
현재 D2 dev_live.json의 지도 revision 2는 다른 담당 설정이라 변경하지 않았다.
실제 A3 배정·작업·예산을 이 개발 노드가 자동으로 연결한다고 보지 않는다.
C3 표면 연결의 실제 DDS 시험도 A3를 포함한 격리 domain과 합성 문맥으로 수행했으며 물리 명령 수락은 0건이다.

## 2026-12-06: 실제 후퇴 실행 기반의 조건부 구현

`operational_retract.py`는 A3가 담당하는 실행 원장, 상태 발행, A4 후퇴 명령과 실제
관절 확인을 연결한다. 모의 `CONFIRM_LOAD`와 분리했으며 기본적으로 실제 구동은 비활성이다.
아래 시험은 실제 A3와 시험용 D2/D4/A4의 ROS 연결이다. 실제 Gazebo·로봇 승인 결과가 아니다.

### 수락과 실행 조건

- 시작 시 `enable_retract_arm=true`와 검증된 `retraction_pose_approved`,
  `retraction_joint_names`, `retraction_joint_positions`가 필요하다. 이 설정은 읽기 전용이다.
  시험의 `test_arm_joint`/0.5 값은 운영 자세로 사용하면 안 된다.
- 실제 `/ax/fleet/tasks`의 현재 배정·팀·세대·역할·보류 상태와 D-03 실행 ID를 대조한다.
  D4 배정 확인 응답이 없으면 A4에 명령을 보내지 않는다.
- A4 `/ax/<robot_id>/arm/execute_trajectory`에는 `AUTH_A3_LOCAL_TASK`, 실행 ID,
  빈 부모 Goal, lease_generation=0을 보낸다. A4의 명령 전 권한 검사를 우회하지 않는다.
- 하위 Action 성공만으로 완료하지 않는다. 전송 전 관절 확인 창을 비우고, 새
  `joint_states`가 승인 자세·속도·0.5초 안정 조건을 만족해야 성공한다.
- `VALIDATING → RETRACTING → CONFIRMING_RETRACT → SUCCEEDED` 등의 단계를
  원장·Action Feedback·`RobotTaskStatus`에 일치시킨다. 모의 상태는 기존 구분을 유지한다.

### 중복·취소·재시작

`operational_db`는 모의 원장과 별도의 SQLite 파일이다. 생략하면 `execution_db`에
`.operational.sqlite3`를 붙인다. 전송 전에 실행 의도와 하위 Goal UUID를 FULL 커밋한다.
같은 실행 ID·같은 인자는 저장 결과를 조회하거나 진행 중인 원래 실행을 기다린다.
인자가 다른 요청은 거절하며, 재조회 Goal이 원래 실행을 취소할 수 없다.

취소·배정 철회·시간 초과 시 권한을 무효화하고 정확한 하위 Goal의 취소를 재요청한다.
취소 ACK 자체는 완료 근거가 아니다. 하위 Action 종료와 취소 이후의 신선한 A4
`STOPPED` 관측이 모두 필요하다. 확인하지 못하면 `UNCERTAIN`으로 기록하고 신규 실행을 막는다.
프로세스 재시작 때 미완료 행도 같은 방식으로 복구하며 자동 재전송하지 않는다.
원장 삭제로 이 보류를 우회하면 안 된다. 실제 상태 확인 후 복구 절차 합의가 필요하다.

### 아직 운영 완료로 볼 수 없는 항목

A1 승인 후퇴 자세, 실제 A4·D4 응답, 운영 D2 작업 문맥과 시계·TF 조건을 갖춘
Gazebo 공동 시험은 별도로 필요하다. 이번 변경은 `PICK_AND_STOW`, `UNLOAD_AND_PLACE`,
`LOCK/UNLOCK_HANDOFF`, 실제 LoadState 또는 D3 허가 정책을 추가 구현하지 않는다.
별도의 `ARM_RETRACTED` 공개 토픽도 새로 만들지 않았다. 후퇴 판정은 A3 내부 관절
관측과 Action 결과로 제공하며, D2의 독립 관측과 공개 인터페이스 합의는 구분한다.

시험 파일은 `tools/tests/test_a3_operational_store.py`와
`tools/tests/test_a3_operational_retract_ros.py`에 있다. 실제 장비를 구동하지 않는
시험용 상대 노드로 중복·허위 성공·취소·철회·지연 수락·재시작을 검증한다.
