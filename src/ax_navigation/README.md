# D1 Nav2 주행·정차·복구

## D2 연동 API

빌드 후 설치 환경을 source하면 `from ax_navigation.navigation_client import NavigationClient`로 가져올 수 있다.
D2가 제공한 ROS 노드를 executor에서 spin하고 D1 원장은 이전과 같은 경로로 연다.
Nav2는 경로 계산과 경로 추종 Action의 응답을 200 ms까지 기다린다. 4대 시험에서는 경로 갱신의
응답이 Jazzy 기본값인 20 ms를 넘겨 주행이 중단된 사례를 확인했다.

- `get_execution(execution_id)`는 같은 로봇의 저장된 `goal_uuid`, `state`, `detail`을 포함한 실행 기록을 읽는다.
  기록이 없거나 다른 로봇의 실행이면 `None`이다. 조회는 목표를 재전송하지 않는다.
- 미확정 기록은 `reconcile(execution_id)`로 기존 UUID의 Nav2 결과 조회를 시작하고, executor가 처리한 뒤
  `get_execution`으로 상태를 다시 읽는다. D2는 같은 프로세스에서 이 API로 결과를 가져올 수 있다.
  기본 대기 한도는 단조 시계 10초이며, 격리 시험에서 `timeout_s`를 넘겨 비교할 수 있다.
  `last_reconcile(execution_id)`는 마지막 조회의 결과를 원장에서 읽고, `abandon_reconciliation()`은
  답변 대기를 끝낸다. 시간 초과나 포기 뒤에도 목표 상태·UUID와 실행 예약을 유지한다.
- 센서 수신 지연 비교 시험에서는 `NavigationClient(..., scan_receive_timeout_s=초)`로 D1의 LiDAR
  벽시계 수신 한도만 지정할 수 있다. 기본값은 0.5초이며 ROS 측정 시각의 0.5초 한도와 B2 기준은
  유지된다. 공동 시험 값은 A4·B4와 허용 RTF를 맞춘 뒤 지정한다.
  D1을 불러오는 프로세스가 `use_sim_time=true`이면, 실행 전에
  `export AX_D1_SCAN_RECEIVE_TIMEOUT_S=0.90`을 지정해 비교할 수 있다.
  0.90초는 개발 시험 예시이며, 같은 측정 시각의 LiDAR 재전송은 수신 만료를 연장하지 않는다.
  D1 구독 큐는 입력마다 최근 스캔 하나를 보관해 executor가 밀릴 때 과거 스캔을 연속 처리하는 부담을 줄인다.
  시뮬레이션에서 센서나 위치 메시지가 해당 `/clock`보다 먼저 도착하면, 그 시각까지 기다려 적용한다.
  기다리는 동안 기존 표본은 원래 유효 기간에만 사용하며 무효 입력은 즉시 반영한다.
  실제 Nav2 수락과 B1 단절 후 취소를 재현할 때는 빈 ROS domain과 새 출력 폴더를 사용한다.

  ```bash
  AX_D1_SCAN_RECEIVE_TIMEOUT_S=0.90 \
    python3 tools/check_w4_gazebo_recovery.py --domain 71 --outage b1 \
    --output log/d1_scan_recovery_trial
  ```

  시험 도구는 주행을 잠근 상태에서 Nav2 목표 취소와 독립 상태 토픽을 대조한다.
  `--all-nav2`를 지정하면 계획 창고의 네 로봇에 B2를 기동하고 Nav2를 로봇별로 순차 기동한 뒤
  `robot_2`에서 센서 단절과 목표 취소를 시험한다. 같은 PC에서 DDS 발견 설정을 함께
  비교하려면 `--dds-profile src/ax_description/config/fastdds_localhost_4robots.xml`을 추가한다.
  카메라가 필요 없는 별도 조건에서는 `--navigation-only`를 지정한다.
  `--all-nav2 --measure-idle-d2`는 작업 배정이 없는 D2 개발 노드를 함께 실행하고
  20초 동안 앞·뒤 LiDAR 수신 간격과 B4 센서·위치 유효 판정을 결과 JSON에 기록한다.
  이 측정은 B3 통로 관측을 공급하지 않으므로 B4의 전체 허가 상태와 센서별 유효 판정을
  구분해서 읽는다.
  센서 보류 중 취소가 거절된 직후 원래 목표의 확정 결과가 도착하면 원장에 그 결과를
  반영한다. 센서 보류와 재시도 승인 요건은 그대로 적용된다.
  D2의 4대 모의 ROS 시험에서는 임시 원장 쓰기와 D1 콜백이 같은 실행기에서 처리된다.
  디스크 지연의 영향을 비교하려면 운영 원장과 분리된 시험에서만
  `TMPDIR="$(mktemp -d /dev/shm/ax-d2-diagnostic.XXXXXX)"`를 시험 프로세스에 지정한다.
  이 디렉터리의 데이터는 시스템 재시작 후 보존되지 않는다.
  D1과 D2를 설치한 ROS 환경에서 이 조건으로 4대 두 작업 사례를 실행한다.

  ```bash
  TMPDIR="$(mktemp -d /dev/shm/ax-d2-diagnostic.XXXXXX)" \
    python3 -m unittest discover -s tools/tests -p test_d2_live_node_ros.py \
      -k two_tasks_four_robots_complete
  ```
- 현재 지원 ID는 모델·Nav2 런치와 동일한 `robot_1`~`robot_4`다. 추가 로봇은 모델 역할·런치·운영 등록을
  함께 연결한 후 지원 목록을 확장한다.

## W6 대기 지점

`ax_navigation.waiting_location.waiting_goal`은 D가 제공한 최신 `RegisteredLocation`의
대기 용도, 가용 상태, 지도·지점 revision과 역할별 map 정차 자세를 대조한다.
승인된 B3 영역과 로봇 footprint를 사용해 위치·방향 허용 오차를 포함한 전체 외곽이
대기 구역 안에 들어가고 접근·통로·작업대 구역과 겹치지 않을 때 map 목표를 반환한다.
`NavigationClient.submit_waiting(...)`은 같은 검증을 통과한 뒤에만 실행 원장에 예약하고
Nav2로 대기 목표를 전송한다.
D는 이 목표를 보내기 전에 최신 관측, 점유와 배정, 경로 및 필요한 허가를 확인한다.
도착과 A4 정차는 기존 D1 API로 각각 확인한다. 저장소의 B3 개발 영역은 미승인 상태다.
rev3 지도에서 기존 시험용 `wait_src`(-1.2, 1.5)와 `wait_dst`(14.3, 3.5)의 AX_2 외곽 주변 셀은
free였다. 등록 지점과 B3 영역이 같은 revision으로 공급되고 영역이 승인돼야 목표를 반환한다.
폭 2.0 m인 대기 구역의 중심은 위치 0.10 m·방향 0.10 rad 공차를 더한 AX1 외곽을 담기에 좁다.
`wait_src`의 동쪽 경계를 0.30 m 확장하여 두 모델의 시험 자세를 `(-1.05, 1.5, 0)`으로
옮겼다. 출발 대기 지점의 최종 회전에서 서쪽 랙과의 센서 거리를 확보하기 위한 조정이다.
`wait_dst`는 AX1 `(14.275, 3.5, 0)`, AX2 `(14.3, 3.5, 0)`을 사용한다. 정차 자세는
현재 rev3의 자유 셀과 구역 외곽을 확인했다.
대기 목표는 Nav2에서 별도 정밀 정차 설정을 사용한다. XY 0.05 m와 yaw 0.02 rad에 도달할
때까지 기다린다. 목표 방향 회전의 상한은 0.10 rad/s이며 최종 접근 속도는 0.025 m/s까지 줄인다.
NavFn은 기존 A*로 계획하고 경로 생성이 실패하면 Dijkstra로 다시 계산한다. 양쪽 모두
미관측 셀은 통과 금지다.
목표가 바뀌거나 경로가 무효일 때 다시 계획한다. 유효한 경로를 매초 교체하면 Nav2가
정차 판정을 초기화해 최종 방향 정렬이 반복될 수 있다.
대기 주행은 새 A4 `STOPPED` 뒤 AMCL 무이동 갱신을 요청하고 위치 표본 6개를 확인한다.
AX1 도착 대기점은 목표 0.35 m 앞에서 방향을 먼저 맞춘 뒤 마지막 구간을 직선으로 접근한다.
갱신된 도착 위치 추정이 목표에서 0.035 m·0.045 rad를 벗어나면 유효한 B2 상태와 A4 주행 허가를
확인한 뒤 같은 Nav2 목표 안에서 한 번 더 정렬한다. 이때 Nav2의 목표 허용값은 0.025 m·0.030 rad다.
재정렬 뒤 위치 추정 오차가 0.055 m·0.055 rad를 넘거나 관측 증거가 만료되면 실패로 종료한다.
재정렬 중 컨트롤러가 진척 부족을 보고하면 새 A4 정차와 AMCL 표본으로 같은 최종 기준을 확인한다.
출발 대기점과 AX2의 재정렬 개시 기준은 0.065 m·0.060 rad이고 재정렬 뒤 기준은 0.080 m·0.080 rad다.
D1 원장에는 정밀 정차 선택을 기록해 같은 실행 ID의 재조회와 승인된 재시도에 사용한다.
Gazebo 정밀 정차 검증에는 `AX_SIM_LOW_LOAD_PROFILE=true`와 `AX_SIM_CLOCK_MAX_HZ=250`을
사용한다. 이 설정은 10 ms 물리 계산과 25 Hz LiDAR를 사용한다. 25 ms 대기 부하 설정에서는
도착 대기점 재정렬 중 차체 밀림과 진척 부족으로 주행이 종료되는 경우를 관측했다.
10 ms 설정의 AX1 종단 시험에서 출발·도착 대기점의 Gazebo 위치 오차는 0.088 m·0.056 m였다.
도착 대기점 단독 재시험은 0.046 m였으며 두 시험 모두 위치 0.10 m·방향 0.10 rad 기준을 충족했다.
B3 파일이 미승인인 동안 D1은 실제 대기 목표 생성을 거부한다.
격리 검증에는 `check_w4_gazebo_recovery.py --waiting-fixture wait_src` 또는
`--waiting-fixture wait_dst`를 사용한다. 격리 ROS 도메인에서 D2 재고 스냅샷을
보내고 D2 어댑터를 거쳐 Nav2에 전달한다. 시험 메모리에서만 B3 승인 사례를
모사하며, 구동 잠금 상태에서 경로 생성과 목표 수락·취소를 확인한다.
같은 원점·해상도·지도 모드의 비교 지도를 쓰려면 `--waiting-map <지도.yaml>`을
추가한다. 시험 결과에는 목표점뿐 아니라 Nav2 경로의 위치·방향과 실제 비교 지도
경로를 기록한다. 기존 rev3의 `wait_dst` 계획을 AX_2 외곽으로 검사했으며
통로의 미관측 셀과 겹치는 자세를 확인했다. 개발용 재관측 지도에서는 동일 목표의
새 계획 전체에서 채택 외곽의 겹침 여부를 다시 확인했다.

## K0 독립 관측용 Nav2 UUID

격리 시험에서 목표를 보내기 전에 Nav2의 Action 상태 채널을 녹화한다. 각 메시지의
`status_list[].goal_info.goal_id.uuid`를 16진수로 바꾸면 D1 원장의 `goal_uuid`와 대조할 수 있다.
`status_list[].status`는 Nav2 상태이며 A4 정차의 근거는 별도로 수집한다.

```bash
ros2 bag record -o nav2-status --include-hidden-topics --topics \
  /ax/robot_1/navigate_to_pose/_action/status /ax/robot_2/navigate_to_pose/_action/status \
  /ax/robot_3/navigate_to_pose/_action/status /ax/robot_4/navigate_to_pose/_action/status
```

공통 시험에서는 `tools/check_k0_observations.py capture`로 동일 ROS domain의
Nav2·A3·C4 Action 상태, C4 시도 피드백, A2 부착 전이, C4 보유 상태,
A3 적재 상태를 JSONL로 남긴다. 보유·적재 상태에는 유효성·출처를 함께 기록한다.
시험할 원장에서 독립적으로 작성한 키와 기대 상태를 JSON 배열로 저장해 `compare`에
넘긴다. 기록 누락은 `INCONCLUSIVE`, 같은 UUID의 반대 종료 상태는 `MISMATCH`다.
C4 시도와 원시 부착 전이는 해당 실행 또는 로봇 스트림에서 기대 순서대로 대조한다.
C4 피드백의 시도 기록과 A2 원시 부착 신호는 각각 비교하며 물체 자세의 독립 측정은
별도 증거로 수집한다.

```bash
python3 tools/check_k0_observations.py capture observed.jsonl --robots robot_1 robot_2 --seconds 60
python3 tools/check_k0_observations.py compare observed.jsonl expected.json
```

D1의 종료 상태만 대조할 때는 `compare observed.jsonl --d1-ledger /path/to/d1/*.sqlite`로
시험 원장을 읽기 전용으로 열어 UUID와 결과를 자동 대조한다.

## W4 주행 복구

입력 손실 또는 Nav2 실패 뒤 D1은 기존 goal의 종료와 새 A4 정지 표본을 확인한다.
모든 재시도는 D가 해제한 보류와 위임한 `NAV_RETRY` 예산을 전제로 한다.

- `NavigationClient.recovery_status(execution_id)`로 저장된 UUID, Action 결과, 입력 이상,
  보류 원인, 종료 뒤 현재까지 유효한 정지·구동 허가를 읽는다.
- 프로세스 재시작이나 응답 유실 뒤에는 `reconcile(execution_id)`가 저장된 UUID로 Nav2에
  `GetResult`를 요청한다. 종료 결과를 확인할 수 없으면 실행은 미확정으로 남는다.
- 신뢰된 D 호출자는 종료된 실행과 동일한 배정·지도 목표, 새 실행 ID, 해당 해제·예산 및
  단조 시계 기한을 `retry(...)`로 전달한다. D1은 입력, A4 정지·주행 허가, 로컬 예산 사용 이력을
  확인한 뒤 UUID를 예약한다. 운영 D2/D4 발급·호출 연결과 실제 주행 복구는 공동 시험 항목이다.

[W4 시험 결과와 재현 방법](../../docs/evidence/w4_d1/README.md)

## W3 실행 관리 기반 — 2026-11-17

`scripts/navigation_execution.py`는 SQLite 로컬 원장과 실행 상태 머신,
`scripts/navigation_client.py`는 Nav2 NavigateToPose Python 어댑터다.
기존 launch에는 자동 연결하지 않았다. D2 dispatcher·공통 메시지·A4 정책은 변경하지 않는다.

- 호출자는 D가 승인한 execution_id·assignment_id·assignment_generation과 map 목표를 제공한다.
  이 모듈은 ID를 발급하거나 배정의 유효성을 승인하지 않는다.
- 최초 전송 전에 인자·UUID·SENDING을 커밋한다. 같은 ID 재호출은 저장된 상태를 반환하며
  목표·배정 변경은 거절한다. 로봇별 미확정 실행이 있으면 다른 실행도 거절한다.
- 전송 예외는 UNKNOWN으로 유지한다. 재시작 뒤 송신 가능성이 있는 목표는 W4 복구 조회를 사용하며,
  최초 예약만 남은 PREPARED는 상위 대조가 필요하다.
- 수락 거절·ABORTED·CANCELED·ARRIVED를 저장한다. 취소 응답 수락만으로 CANCELED로 만들지 않는다.
  ARRIVED는 Nav2 성공이며 실제 정차·조작 가능 상태를 뜻하지 않는다.
- `stopped_after_arrival(execution_id)`는 현재 실행의 Nav2 도착 시각 이후에 발행·수신한
  자기 로봇 A4 Schema 2 `STOPPED`를 조회한다. ROS stamp와 수신 경과가 모두 0.3 s 이내여야 한다.
  새 실행이나 ROS 시각 역행 시 이전 도착 근거를 폐기하며, 재시작 후 저장된 ARRIVED만으로 정차를 복원하지 않는다.
- 어댑터는 한 로봇·하나의 SingleThreadedExecutor에서 사용한다. 원장은 영속 로컬 경로에 두고
  네트워크/동기화 폴더를 피한다. 임시 원장은 아래 통신 검사에만 사용한다.

검증:

```bash
python3 -m unittest discover -s tools/tests -p test_d1_navigation_execution.py -v
# 실제 노드가 없는 격리 domain을 먼저 확인하고 선택한다.
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=<격리값> ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 tools/check_d1_navigation_transport.py
colcon build --packages-up-to ax_navigation
```

통신 검사기는 모의 Nav2 Action 서버와 시험용 위치·scan 입력을 실행한다.
저장 UUID와 실제 Action UUID 일치, 성공·중복 전송 방지·수락 거절·입력 손실 취소,
도착 전 정지 근거 거절·도착 후 정지 근거 수락 및 만료를
확인하며 속도 토픽을 발행하지 않는다.
실제 B2/A4 연결 주행·정차, D3 허가 소비, D2 dispatcher 연결,
실제 정차 후 완료 판정 검증은 남아 있다. C1 수집 결과는
[W3 검증 기록](../../docs/evidence/w3_2026-11-23/README.md)에 있다.

### D1 입력 감시·취소 — 2026-11-18

어댑터는 자기 로봇의 `localization/health`와 전·후방 `scan_filtered`를 구독한다.
위치 상태는 valid·자기 robot_id·OK를 요구한다(DEGRADED/LOST/UNKNOWN은 주행 불허).
LiDAR는 자기 로봇 frame·비어 있지 않은 ranges·유한하고 올바른 범위 설정을 요구하며,
NaN·음수·음의 무한대는 무효, 양의 무한대는 기존 costmap의 inf_is_valid와 같이 허용한다.

- 위치 수명은 D-05의 1.0 s, 각 scan 수명은 기존 D1 costmap의 개발값 0.5 s다.
  ROS stamp 나이와 CLOCK_BOOTTIME 수신 경과를 모두 검사한다. 미래 0.05 s 초과,
  0 stamp·비유한 시각·ROS 시간 역행도 거절한다. 시간 역행 시 기존 입력을 폐기한다.
- 입력 미준비 시 새 목표를 전송하지 않는다. 이동/수락 대기 중 문제가 생기면 첫 원인을
  로컬 holds 테이블에 저장한다. ACTIVE 목표에는 취소를 요청하고, 수락 대기 중이면
  수락 직후 취소한다. STEADY_TIME 50 ms 타이머는 sim time 정지 중에도 검사한다.
- 입력 회복·Action 종료·프로세스 재시작 뒤에도 보류를 유지한다.
  상위 해제와 재승인을 받은 경우 위 W4 재시도 경로를 쓴다.
  취소 거절/통신 예외는 UNKNOWN으로 남기며 취소 요청만으로 정지했다고 선언하지 않는다.
- 감시는 D1 취소 요청이며 A4 구동 차단을 대신하지 않는다. 실제 정차·정지 지연,
  WSL 호스트 절전 복귀 및 실제 B2/Gazebo 주행 시험은 미검증이다.

`test_d1_navigation_watchdog.py`가 만료·무효·정지된 sim clock·역행·보류 영속화를 검사한다.
`check_d1_navigation_transport.py`는 격리 domain에서 모의 B2/scan과 모의 Nav2만 발행해
LOST 및 위치/양쪽 scan 수신 중단에 따른 실제 Action 취소 왕복을 검사한다.
실제 운영 domain에서 실행하지 않는다.

2026-11-09: 두 로봇의 Nav2 설정·기동·모의 경로 계산을 확인했다.
실제 지도·B2 위치 추정·A4 게이트를 연결한 주행/정차 시험은 수행하지 않았다.

## 소유권과 입력

- D1은 controller_server·planner_server·bt_navigator만 실행한다. 지도 서버와 AMCL을 중복 실행하지 않는다.
- B2 입력: 공통 `/map`, `map → robot_<n>/odom` TF.
- A2 입력: `/ax/robot_<n>/diff_drive_controller/odom`, `robot_<n>/odom → base_link` TF.
- B1 입력: 로봇별 `sensors/front_lidar/scan_filtered`, `sensors/rear_lidar/scan_filtered`.
- TF는 공통 `/tf`·`/tf_static`, 로봇의 base/odom/센서 프레임은 접두사로 구분한다.
- 출력: `/ax/robot_<n>/nav/cmd_vel`, `geometry_msgs/TwistStamped`만 발행한다.
  제어기 입력에 직접 연결하지 않는다. A4 최종 게이트는 별도 담당 구현이다.
- NavigateToPose: `/ax/robot_<n>/navigate_to_pose`. 위 D1 어댑터가 실행 기록과 취소를 처리하며, D2의 실제 호출 연결은 남아 있다.

## 설정

`launch/navigation.launch.py`가 A1 `config/a1_validation.yaml`의 footprint를 읽는다.
robot_1은 **epick·무부하·기록된 주행 자세** 조건의 외곽이다. 현재 팔 자세를 강제하거나 검사하지 않는다.
robot_2는 현재 AX_2 적재함·전후 센서에 여유를 포함한 길이 1.30 m × 폭 1.06 m의 외곽이다
(`x: -0.63~0.67 m`, `y: -0.53~0.53 m`). 통로 통과 여부는 지도·costmap·여유와 함께 확인하며,
경로를 만들기 위해 외곽을 임의로 줄이지 않는다. 적재물이 이 외곽 안에 있는지도 별도 확인한다.
robot_3/4는 동일 역할의 개발 모델 외곽을 재사용하며, 이번 실행 검증은 robot_1/2만 했다.

- local costmap: 로봇별 odom 기준 6×6 m rolling window.
- global costmap: map 기준, B2 공통 지도 + 로봇별 전후 LiDAR.
- 두 costmap 모두 polygon footprint·장애물·inflation layer를 사용한다.
- 각 LiDAR 관측의 갱신 기대 시간은 0.5 s다. 미갱신 시 costmap을 최신으로 간주하지 않는다.
- 개발값: 선속도 0.15 m/s, 각속도 0.2 rad/s, 가속도 0.15 m/s²·0.2 rad/s²,
  목표 허용 오차 0.1 m·0.1 rad. 실제 정차 허용값이나 성능 검증값이 아니다.
- A* Navfn과 Regulated Pure Pursuit를 사용한다. 경로 추종기는 전진 기준 속도 0.15 m/s와 costmap footprint 충돌 예측을 사용한다. 센서 높이 밖의 장애물·팔 자세·적재 안정성·통로 허가는 별도 입력과 검증이 필요하다.
- W2 BT는 경로 계산·추종만 연결한다. Spin/BackUp/자율 복구/강제 costmap 지우기는 추가하지 않았다.
- 기본 `autostart=false`: 실제 입력과 A4 연결을 확인하기 전 주행 기능을 활성화하지 않는다.
  lifecycle manager의 자동 프로세스 재시작은 구성하지 않았다.

## 빌드와 실행

Ubuntu 24.04 / ROS Jazzy / Nav2 1.3.13에서 확인했다.

```bash
sudo apt-get install ros-jazzy-navigation2 ros-jazzy-nav2-bringup
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to ax_navigation ax_perception ax_control ax_localization
source install/setup.bash
ros2 launch ax_navigation navigation.launch.py robot_ids:=robot_1,robot_2
```

실제 운용 전에 B2 지도·위치 신뢰성·TF, A2 odom, B1 scan, A4 구동 경로를 공동 확인해야 한다.
모의 검사는 다음과 같이 별도 domain에서 실행한다.

```bash
# 두 터미널 모두 같은 값. 실제 시뮬레이션/운용이 없는 domain을 사용한다.
export ROS_DOMAIN_ID=180 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch ax_navigation navigation.launch.py
# 다른 터미널
python3 tools/check_w2_navigation.py
```

검사기가 **모의** `/clock`·지도·TF·odom·scan을 발행하고 lifecycle을 활성화한다.
두 로봇에 ComputePathToPose만 요청하며 NavigateToPose·FollowPath·바퀴 명령은 보내지 않는다.
확인 뒤 두 프로세스를 종료한다. 모의 입력을 실제 운용 domain에 섞지 않는다.

W2 기초 시험 결과는 [W2 증거](../../docs/evidence/w2/)에 있다. 이후 검증 범위는 위 W3·W4 기록을 따른다.

2026-11-13 최신 AX_2 외곽으로 재검증했다. 두 로봇의 lifecycle 활성화와 각각 78 pose의 경로 계산,
robot_2의 1.30 × 1.06 m footprint 적용, TwistStamped 출력 및 제어기 직접 발행자 부재를 확인했다.
과거 폭 2.06 m 문구를 현재 설정에 맞게 정정했다. [재검증 결과](../../docs/evidence/w2_recheck_2026-11-13/).

### W2 보완 검사 — main 48a0ea6

`tools/check_w2_navigation.py --scenario <조건> --output <새 결과 경로>`로 정상 외에
`obstacle`, `blocked`, `missing_map`, `missing_tf`, `missing_scan`, `stale_tf`, `stale_scan`을 검사한다.
각 조건은 새 격리 domain/launch에서 실행한다. stale 조건은 정상 경로 성공 후 해당 입력을 끊는다.
지도 미수신 시 lifecycle이 active여도 경로가 실패하는지 확인하며, TF 미수신은 기동 대기 상태도 기록한다.
이 도구는 모의 입력·경로 계산만 사용한다. [8조건 결과·W2 인계 자료](../../docs/evidence/w2_complete_2026-11-13/).
