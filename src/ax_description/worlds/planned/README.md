# 두 창고 운반 시험 월드

기본 실행 월드는 질감 버전 `ax_warehouse.world`이며 `ax_warehouse_plain.world`는 같은 구조의 단색 원본이다.
월드 이름은 `ax_test`다. 2026-11-15 요청에 따라 기존 일반 상자 120개와 나머지 샘플 21개를 제거해 **상자 총 2개**만 남겼다.

| 색 | 모델 이름 | 크기(X×Y×Z) | 중심 위치(X,Y,Z), m |
|---|---|---|---|
| 갈색 | `sample_fit_medium_01` | 20×20×20 cm | (-11.2, -5.1, 0.102) |
| 빨강 | `sample_reject_wide_01` | 85×85×25 cm | (-11.2, -3.8, 0.127) |

두 상자는 기존 지면 위치의 동적 물체로 개별 충돌 형상·질량을 유지한다.
갈색은 빈 적재판 72×72×50cm에 개별 크기가 들어가고, 빨강은 폭·깊이가 초과한다는 시험용 표시다.
무게·집기 성공이나 자동 인식 결과를 뜻하지 않는다. `box_samples.json`에 현재 두 상자만 기록한다.

출발 창고는 X -22~-4m, 도착 창고는 X 4~22m다.
통로는 길이 8m·유효 폭 1.8m, 중심 Y 약 -5.02/0/5.08m다.
로봇 1~4 출발 좌표는 (-10,-2.4), (-6.8,0), (-17,-2.4), (-13,-2.4)m다.

## 배터리와 충전소

| 충전소 | Gazebo 월드 좌표 (X, Y), m |
|---|---|
| 출발 창고 남쪽 | (-15.0, -6.5) |
| 도착 창고 남쪽 | (18.0, -6.5) |

`robot_test.launch.py`가 두 월드 모두에 반경 0.45 m의 파란색 충전 패드를 배치한다.
도착 충전 패드와 겹치던 4번 선반(판 3개와 기둥 4개)은 두 월드에서 제거했다.
패드는 충돌 형상이 없는 바닥 표시다. 로봇 중심이 반경 안에서 1초간 정지하면 충전이 시작된다.
시뮬레이션 시작 잔량은 100%다. 완충 상태에서 연속 주행하면 18시간 후 방전되며,
대기전력은 주행 소비전력의 15%다. 완전 방전 상태에서 완충까지 4시간이 걸린다.
소모 모드는 Gazebo 차체의 이동·회전을 기준으로 정하고, 시간은 시뮬레이션 시간을 사용한다.
임무에 예상 소모량이 30%p라면 예비 잔량 22%p를 더해 출발 전 52% 이상을 확보하는 기준으로 사용한다.

로봇별 `/ax/robot_N/battery_state`의 `percentage`는 0~1 비율이며, `power_supply_status`에서
방전·충전·완충 상태를 확인할 수 있다. `/ax/robot_N/battery_low`는 잔량 22% 이하에서 참이다.

실행 중인 Gazebo에는 파일 수정이 자동 적용되지 않는다. ax_description을 다시 빌드하고 월드를 재시작한다.

```bash
colcon build --packages-select ax_description
source install/setup.bash
ros2 launch ax_control simulation.launch.py
```

## 4대 격리 시험 설정

한 PC의 Fast DDS 시험에서 모든 터미널에 같은 ROS domain과 loopback 발견 프로필을 지정한다.
이미 실행 중인 노드는 기존 프로필을 유지하므로 프로필 적용 후 함께 기동한다.

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix --share ax_description)/config/fastdds_localhost_4robots.xml"
```

이 조합에서는 XML이 UDP 인터페이스와 발견 주소를 `127.0.0.1`로 제한한다.
Jazzy의 `LOCALHOST`를 사용하면 RMW가 자체 UDP·SHM 전송 설정을 추가하므로 이 프로필과 함께 쓰지 않는다.

4대 Nav2까지 띄우는 격리 시험에서 시작 응답이 지연될 때는 loopback 발견 서버를
별도 터미널에서 실행하고, 시험 노드를 띄울 터미널에 같은 주소를 지정한다.

```bash
# 발견 서버 터미널
fastdds discovery -i 0 -l 127.0.0.1 -p 18219

# 시험 터미널
export ROS_DISCOVERY_SERVER=127.0.0.1:18219
```

이 설정으로 카메라를 끈 주행 전용 시험에서 Nav2 4개를 순차 활성화하고,
`robot_2`의 센서 단절과 목표 취소를 확인했다. 발견 서버와 카메라 조건을 함께 바꾼 결과다.

카메라 부하의 별도 비교 조건은 Gazebo 실행 앞에 `AX_SIM_CAMERA_RATE_HZ=5`를 붙인다. 기본 카메라는
15 Hz이며 이 옵션은 LiDAR 주기와 카메라 해상도를 변경하지 않는다.
별도 해상도 비교에는 `AX_SIM_CAMERA_WIDTH=320`을 사용한다. 카메라 해상도를
640×480에서 320×240으로 줄이고, 화각을 유지하며 CameraInfo의 초점거리와 주점을
같은 비율로 조정한다. 기본 부하 시험에는 640×480을 사용한다. 고정 마찰 비교 시험은
`AX_SIM_WHEEL_SLIP1`로 고정값을 지정하고 새로 기동한다. 정지 유지와 회전 주행을 함께 평가한다.

2 kg 하중 정차 시험의 팔 끝 이동과 별도 무부하 제자리 회전 시험의 차체 이동을 비교했다.

| `slip1` | 정차 후 팔 끝 이동 | 제자리 회전 중 차체 이동 |
|---|---:|---:|
| 0.05 | 5.31 mm | 26~29 mm |
| 0.04 | 4.06 mm | 22~44 mm |
| 0.025 | 1.83 mm | 182~207 mm |
| 0 | 0.42 mm | 738~739 mm |
| 속도 연동 WheelSlip | 0.37 mm | 12~30 mm |

0.04에서는 정차 후 팔 끝 이동이 줄었고 오른쪽 회전의 차체 이동은 늘었다.
0.025와 0에서는 제자리 회전 중 차체 이동이 크게 늘었다.
팔 끝 이동은 하중 시험의 측정값이며 정차 중 차체 자체의 이동은 별도 기준으로 평가한다.

일반 Gazebo 실행에서 AX1(`robot_1`, `robot_3`)은 Gazebo WheelSlip을 기본으로 사용한다.
정차 때 바퀴의 회전 속도가 0에 가까워지면 옆방향 순응도 작아진다. AX2는 고정값 0.05를
사용한다. AX1을 고정값 0.05로 비교할 때는 `AX_SIM_AX1_SPEED_WHEEL_SLIP=false`를,
다른 고정값을 비교할 때는 `AX_SIM_WHEEL_SLIP1`을 명시한다.

```bash
ros2 launch ax_control simulation.launch.py \
  robot_ids:=robot_1 gui:=false safety:=true
```

AX1 1대와 빈 시험 바닥에서 2 kg 하중 정차를 설정별 2회 추가 시험했다. 정차 이후 약
2.9초의 Gazebo 차체 수평 이동은 고정 0.05에서 5.57~5.79 mm, 속도 연동에서
0.001 mm 이하였고 팔 끝 이동은 5.25~5.43 mm에서 0.42~0.45 mm로 줄었다.
계획 창고 바닥의 AX1 시험에서는 0·1·2 kg 하중별 취소 정지를 검증했다.
정차 후 차체 이동은 세 조건에서 0.002 mm 이하였고, 팔 끝 이동은 0.37~0.42 mm였다.
계획 창고의 0.50 rad/s 제자리 회전에서는 좌우 2회씩 차체 이동이 12.24~30.38 mm였다.
빈 바닥의 저속 회전에서는 0.15 rad/s 최대 5.20 mm, 0.30 rad/s 최대 13.37 mm를
기록했다. 이 수치는 Gazebo의 평면 개발 시험에서 측정했다.

영상이 필요 없는 주행 격리 시험에서는 Gazebo 카메라 브리지를 구독이 들어올 때만 연결하고,
B1은 카메라 처리 없이 띄울 수 있다. LiDAR·IMU·ToF·적재판 접촉 브리지는 계속 연결된다.
G1 기본 부하 및 집기·하역 시험에는 전체 센서 조건을 사용한다.

```bash
AX_SIM_LAZY_CAMERAS=true ros2 launch ax_control simulation.launch.py \
  robot_ids:=robot_1,robot_2,robot_3,robot_4 gui:=false safety:=true
# 다른 터미널에서 같은 ROS domain과 DDS 설정으로 실행
ros2 launch ax_perception sensors.launch.py \
  robot_ids:=robot_1,robot_2,robot_3,robot_4 process_cameras:=false
```

WSL2에서 지원되는 NVIDIA GPU를 선택하는 별도 비교는 Gazebo 실행 프로세스에만 아래 값을 준다.
Gazebo Ogre 로그(`~/.gz/rendering/ogre2.log`)의 `GL_RENDERER`와 카메라 입력을 함께 확인한다.

```bash
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  ros2 launch ax_control simulation.launch.py \
  robot_ids:=robot_1,robot_2,robot_3,robot_4 gui:=false
```

GPU 선택은 PC별 설정이다. Mesa 확장 우회 설정과 센서값 동등성은 별도로 검증한다.
2026-12-06 RTX 4060 Ti 탑재 WSL2 PC의 Gazebo+B1 4대 대기 비교에서, 60초 기준
640×480·15 Hz의 CPU 렌더링은 RTF 0.164, NVIDIA 렌더링은 0.355였다.
NVIDIA 및 320×240·5 Hz 개발 조건은 RTF 0.484였고 앞·뒤 LiDAR 8개의
최대 수신 간격은 0.396초였다. 각 조건에서 RGB-D 수신을 확인했다. 이 수치는
A4·B4·B2·Nav2·D2를 모두 실행한 부하나 실제 주행의 판정 근거로 쓰지 않는다.

후속 격리 시험에서는 RTX 4060 Ti, 발견 서버, A4 구동 잠금, 개발용 D1 수신 한도
0.90초를 사용했다. B1·A4·B2 및 Nav2 4개가 실행된 상태에서 `robot_2` 목표의
8초 활성 구간 RTF는 기본 카메라 640×480·15 Hz에서 0.239, 320×240·5 Hz에서
0.254였다. 두 조건 모두 센서 단절 후 목표 취소와 A4의 새 STOPPED를 확인했다.

기본 카메라·B4·대기 중인 D2를 포함한 4대 부하에서는 앞·뒤 LiDAR 수신 최대 공백이
기본 10 Hz에서 0.603초였다. 개발 옵션 `AX_SIM_LIDAR_RATE_HZ=15`에서 0.353초로
줄었으며, 두 조건의 20초 RTF는 약 0.227이었다. 15 Hz에서 D1 기본 감시 한도인
0.5초로 목표 수락·센서 단절·취소·A4 정차 확인을 통과했다.
B4 센서별 유효 판정에는 여전히 만료가 있었으며, 이 시험에는 B3 통로 관측과 D2 작업 배정을 넣지 않았다.

`AX_SIM_CLOCK_MAX_HZ=50`은 Gazebo에서 ROS로 전달하는 `/clock` 갱신의 상한을
벽시계 기준 50 Hz로 설정한다. 센서 갱신율과 Gazebo 시각 진행 속도는 이 옵션에서
설정하지 않는다. Gazebo가 보낸 시각만 전달하며 역행은 즉시 보낸다. 옵션이 없으면
기존 ROS–Gazebo 브리지가 `/clock`을 전달한다.

2026-12-07 RTX 4060 Ti의 4대 대기 부하 60초 측정에서 기본 센서·1 ms 물리의
RTF는 0.162에서 0.233, 최대 LiDAR 수신 간격은 0.846초에서 0.607초로
달라졌다. 후자는 50 Hz 시계 옵션을 사용했다. 2 ms 물리, 50 Hz 시계,
구독 시에만 카메라를 중계하는 브리지, B1의 미구독 출력 변환 생략을 함께 쓴
측정은 기본 센서에서 RTF 0.288, LiDAR 최대 간격 0.521초였다. 세 측정 모두
계약의 RTF 하한 0.5 및 B4 LiDAR 수신 간격 0.25초를 충족하지 못했다.

최신 A4·B4의 4대 대기 부하에서는 320×240·5 Hz 카메라와 25 Hz LiDAR에서
20초 RTF 0.241, 최대 수신 간격 0.310초를 기록했다. 같은 카메라로 LiDAR를
30 Hz로 올린 60초 시험은 RTF 0.250, 최대 수신 간격 0.323초였다.
두 측정 모두 B4의 0.25초 기준을 초과했다. 30 Hz 시험 중 robot_3의 B2는
`ESTIMATE_INVALID`를 보고했다.

물리 계산 간격을 2 ms로 늘린 개발 조건은 320×240·5 Hz 카메라 및 25 Hz LiDAR에서
60초 RTF 0.341, 최대 수신 간격 0.241초였다. 앞·뒤 LiDAR 8개 모두 B4에서 무효
판정이 0회였다. 이 시험은 대기 부하이고, B3 통로 입력과 robot_3 위치 유효성,
계약 D-09의 RTF 감시 하한 0.5, 물리 정차 및 하중 검증은 별도 판정 항목이다.

```bash
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  AX_SIM_PHYSICS_STEP_MS=2 AX_SIM_CAMERA_WIDTH=320 AX_SIM_CAMERA_RATE_HZ=5 \
  AX_SIM_LIDAR_RATE_HZ=25 ros2 launch ax_control simulation.launch.py \
  robot_ids:=robot_1,robot_2,robot_3,robot_4 gui:=false safety:=true
```

`AX_SIM_PHYSICS_STEP_MS=2`는 실행별 임시 월드에만 적용한다. 일반 실행과 G1 기본
센서 검증에서는 1 ms와 원래 센서 설정을 사용한다.

옵션으로 다시 실행한 시험에서 Nav2 네 대를 활성화했고, 20초 대기 측정 중
RGB-D 여섯 개 모두 동기화와 깊이 유효를 보고했다. 최대 LiDAR 수신 간격은
0.215초였다. `robot_2`의 B1 입력을 끊자 D1 보류와 Nav2 취소가 기록됐으며,
입력이 돌아온 뒤 새 A4 STOPPED 증거와 재시도 차단을 확인했다.

같은 센서 구성의 5 ms 비교에서는 60초 RTF 0.428과 최대 LiDAR 수신 간격
0.217초를 기록했다. 이 조건은 비교용으로 측정했다.
최신 B2를 설치한 10 ms 비교는 60초 RTF 0.473, 5초 구간 RTF 0.468~0.482,
최대 LiDAR 수신 간격 0.185초를 기록했다. 네 대의 LiDAR 및 위치 무효 판정은
0회였고, 계약 D-09의 RTF 감시 하한에는 미달했다. 10 ms에서 주행과 하중 조건의
물리 검증은 별도 시험 범위다.

### 기본 센서와 1 ms 물리에서 Gazebo 후처리 비교

`AX_SIM_SERIAL_POSTUPDATES=true`는 실행별 임시 월드에 Gazebo의 순차 후처리
정책을 적용한다. 센서 해상도와 갱신율, 물리 시간 간격, 충돌 검출기와 솔버는
기존 설정을 그대로 사용한다.

```bash
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  AX_SIM_CLOCK_MAX_HZ=50 AX_SIM_LAZY_CAMERAS=true \
  AX_SIM_SERIAL_POSTUPDATES=true ros2 launch ax_control simulation.launch.py \
  robot_ids:=robot_1,robot_2,robot_3,robot_4 gui:=false safety:=true
```

RTX 4060 Ti·WSL2에서 Nav2 네 대와 대기 D2까지 포함한 90초 비교에서는
카메라 640×480·15 Hz, LiDAR 10 Hz, 물리 1 ms를 사용했다. 두 실행 모두
`/clock` 상한 50 Hz, 구독 시 카메라 중계, 로봇별 배터리 자세 발행을 사용했다.

| Gazebo 후처리 | 평균 RTF | 최저 5초 RTF | 최대 LiDAR 수신 간격 |
|---|---:|---:|---:|
| 병렬 | 0.335 | 0.316 | 0.447초 |
| 순차 | 0.374 | 0.359 | 0.409초 |

순차 설정에서도 RGB-D 여섯 개가 모두 동기화와 깊이 유효를 보고했다.
안전 및 주행·정차·하중 판정에는 별도의 통합 검증이 필요하다.

위 옵션을 일반 launch에 적용하고 기본 배터리 경로로 실행한 60초 검증에서는
평균 RTF 0.385, 최저 5초 RTF 0.367, 최대 LiDAR 수신 간격 0.380초였다.

같은 PC에서 별도로 수행한 45초 격리 시험은 Gazebo·A2·A4·B4로 네 대를
실행했다. 기본 센서를 켜고 카메라 입력 24개와 LiDAR 8개를 받아 본 경우
평균 RTF는 0.412였고, 센서를 끈 경우에는 0.730이었다. 이 비교는 센서
처리 부하를 추정하는 용도다. 1 ms를 유지하고 충돌 검출기만 FCL로 바꾼
전체 부하 비교에서는 평균 RTF 0.266을 기록했다.

### 기본 카메라를 사용하는 4대 대기 개발 실행

WSL2 Ubuntu 24.04에서 워크스페이스를 불러온 뒤 저장소 루트에서 실행한다.

```bash
bash tools/run_four_robot_simulation_dev.sh
```

Gazebo와 안전 노드를 네 대 띄운다. 물리 스텝은 2 ms, LiDAR는 16 Hz,
카메라는 640×480·15 Hz, `/clock` 중계 상한은 50 Hz다. 통합 대기 측정은
Fast DDS 수정 빌드와 구독 기반 B1 카메라 처리(`lazy_rgb:=true`), Nav2 네 대,
CPU 모드의 C1과 실행 가능한 A~D 노드를 함께 사용했다.

55초씩 두 차례 측정한 평균 RTF는 0.425와 0.431이었다. 같은 구성의 20 Hz
LiDAR 시험은 0.398이었다. 두 차례의 최대 LiDAR 수신 간격은 각각 0.208초와
0.210초였으며 앞·뒤 LiDAR 무효 판정은 0회였다. 계약 D-09의 RTF 하한은
0.5다. 이 수치의 검증 범위는 네 대가 켜진 대기 상태다.

### 저부하 개발 프로필

RTX 렌더러를 사용하는 WSL2에서 4대 대기 부하용 저부하 개발 프로필은
다음과 같이 실행한다.

```bash
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  AX_SIM_LOW_LOAD_PROFILE=true ros2 launch ax_control simulation.launch.py \
  robot_ids:=robot_1,robot_2,robot_3,robot_4 gui:=false safety:=true
```

이 프로필은 카메라 320×240·3 Hz, LiDAR 25 Hz, 물리 10 ms 및 DART의
Bullet 충돌 검출과 PGS 솔버를 사용한다. 카메라 중계는 구독자가 있을 때
시작하고, 배터리 노드는 로봇별 Gazebo 자세에서 시뮬레이션 시각과 이동량을
읽는다. 프로필의 센서·물리 설정은 `AX_SIM_CAMERA_*`,
`AX_SIM_LIDAR_RATE_HZ`, `AX_SIM_LAZY_CAMERAS`, `AX_SIM_PHYSICS_STEP_MS`보다
우선한다. G1 기본 부하는 카메라 640×480·15 Hz, LiDAR 10 Hz와 물리 1 ms로
검증한다. 실제 구동과 하중에 대한 물리 검증은 별도 시험 항목이다.

Nav2 네 대와 대기 중인 D2를 포함한 180초 측정에서 평균 RTF는 0.514였고,
앞·뒤 LiDAR 8개의 최대 수신 간격은 0.231초였다. 5초 구간 RTF 최저값은
0.462였으며, 측정한 35개 구간 중 9개가 계약 D-09 하한 0.5에 미달했다.

RTX 4060 Ti를 사용하는 WSL2에서 기본 카메라 640×480·15 Hz, LiDAR 10 Hz,
물리 1 ms를 고정한 단계별 대기 부하의 RTF는 다음과 같았다.

| 실행 구성 | 측정 시간 | RTF |
|---|---:|---:|
| Gazebo·A2·A4·B4 | 30초 | 0.236 |
| B1 추가 | 30초 | 0.194 |
| B2 추가 | 30초 | 0.185 |
| Nav2 4대 추가 | 30초 | 0.177 |
| 대기 D2와 계측 구독 추가 | 60초 | 0.162 |

같은 전체 구성에서 `AX_SIM_LAZY_CAMERAS=true`로 카메라 브리지만 연결 시점을
바꾼 60초 재시험은 RTF 0.174였다. 최대 LiDAR 간격은 두 시험에서 각각
0.846초, 0.810초였다. 두 조건에서 RGB-D 6개 모두 동기화 및 유효 깊이를
보고했다. 단계별 재현에는 `check_w4_gazebo_recovery.py`의
`--all-nav2 --measure-idle-d2 --benchmark-only --measure-stages`를 사용한다.

10 ms에서 카메라 주기만 바꾼 결과, 3 Hz에서는 RTF 0.503(5초 구간
0.487~0.518)·최대 LiDAR 간격 0.184초였으며 2 Hz에서는 RTF 0.474
(5초 구간 0.432~0.514)·최대 LiDAR 간격 0.223초였다. LiDAR와 위치 입력의
무효 판정은 두 시험 모두 0회였고, RTF는 두 시험 모두 일부 구간에서 0.5에 미달했다.

현재 B2 채택 지도 revision 3은 도착 충전소 주변 4번 선반을 제거한 질감 월드로 만들었다. 두 월드에 대한 지도 적용 상태는 [B2 적용 월드 목록](../../../ax_localization/maps/ax_warehouse/applicable_worlds.yaml)에 기록한다.

### 4대 실시간 개발 모드

`ax_description`·`ax_perception`·`ax_safety`를 빌드하고 워크스페이스를 불러온 뒤
저장소 루트에서 아래 오버레이를 각각 한 번 빌드한다. 제어기 오버레이는 Jazzy
4.48.1용이며, 성능 시험에서는 Fast DDS 수정 빌드도 함께 사용했다.

```bash
bash tools/build_jazzy_sim_control_overlay.sh "$HOME/.cache/ax-jazzy-sim-control"
bash tools/build_jazzy_fastdds_overlay.sh "$HOME/.cache/ax-jazzy-fastdds"
```

ROS 도메인과 발견 설정은 위의 4대 격리 시험과 같이 맞춘다. Gazebo·B1·Nav2 등
모든 시험 터미널에서 프로젝트 환경을 불러온 뒤 Fast DDS 오버레이를 적용한다.

```bash
source "$HOME/.cache/ax-jazzy-fastdds/install/local_setup.bash"
```

Gazebo 터미널에서 다음 명령으로 4대 Gazebo와 안전 노드를 실행한다.

```bash
AX_SIM_CONTROL_OVERLAY="$HOME/.cache/ax-jazzy-sim-control" \
  bash tools/run_four_robot_simulation_dev.sh --rtf1
```

이 개발 프로필은 카메라 320×240·3Hz, LiDAR 10Hz, 물리 25ms와 제어기 40Hz를
사용한다. Gazebo 실행 속도 상한은 해제한다.
제어기 오버레이는 물리 스텝 시각을 관절 표본에 전달하며 이 구성에서는
`/clock` 상한이 50Hz다. 오버레이 환경 변수를 생략한 실행에는 100Hz 상한을 사용한다.
시뮬레이터 시각 전달 문제는 ros2_control 공개 이슈에 기록되어 있다. [ros2_control 이슈](https://github.com/ros-controls/ros2_control/issues/3683)

별도 터미널에서 동일한 ROS 설정을 불러온 뒤 B1을 실행한다. 성능 시험에 사용한
B1 옵션은 다음과 같다.

```bash
ros2 launch ax_perception sensors.launch.py \
  robot_ids:=robot_1,robot_2,robot_3,robot_4 lazy_rgb:=true lazy_arm_rgbd:=true
```

전방 RGB-D는 계속 처리된다. 팔 RGB-D는 처리 영상·깊이·카메라 보정·점군을
요청하는 구독자가 연결되면 처리한다. 각 입력의 해상도와 갱신율은 그대로 사용한다.

## 질감과 단색 보존 월드

2026-11-12 사용자 결정으로 기준 월드를 질감 버전으로 바꿨다. 채택 근거는 현실성(무늬 없는 단색 면 대신 바닥·벽·선반·상자 질감)이다.
카메라 기반 비교(C)에서는 질감이 성능을 높인다고 수치로 판정하지 못했다. 그래서 이 월드를 카메라 성능 향상의 근거로 쓰지 않는다.

| 파일 | 내용 | sha256 |
|---|---|---|
| `ax_warehouse.world` | 기준(기본). 단색 월드의 재질 91개에 `<pbr><metal><albedo_map>`만 더한 생성 파일 | `c887753c…` |
| `ax_warehouse_plain.world` | 단색 보존본. 같은 두 상자 배치의 단색 원본 | `16ee0b22…` |

- **구조:** 대상 재질은 바닥 5·벽 22·랙 기둥 36·선반판 27·운반 상자 0·샘플 1개다. 갈색 상자는 C1 학습에 사용한 재질을 쓴다.
  geometry·pose·collision·inertial·plugin과 월드 이름 `ax_test`는 두 파일이 같다.
- **단색 보존 이유:** 채택 지도 revision 1은 상자를 제거하기 전 단색 월드에서 만들었다(`map_info.yaml` 월드 해시 `9b5bb281…`).
  구조를 바꿀 때 고치는 원본도 이 파일이다. 질감과 무관한 비교·회귀가 필요할 때 단색 월드로 실행한다.

```bash
ros2 launch ax_description robot_test.launch.py                                          # 기준(질감)
ros2 launch ax_description robot_test.launch.py world:=planned/ax_warehouse_plain.world   # 단색 보존본
```

- **질감:** `textures/`의 JPG 33장과 `textures_manifest.json`, 합계 약 14.8 MB.
  - 외부 이미지 없이 `tools/gen_textures.py`가 절차적으로 만든다(seed 20261112, 바닥·벽 220 px/m, 랙 기둥 512 px/m, 선반판 256 px/m, 상자 512 px, 샘플 256 px, JPG 품질 92).
  - 기존 ambient·diffuse 색에 곱해지는 밝기 변조 이미지라 단색 월드보다 바닥이 약 21% 어둡게 보인다(밝기 보정 안 함).
  - 벽에는 구역 표지(AN-01 등), 상자에는 크기별 라벨(AX-180 등)이 있다.
- **경로:** `albedo_map`은 `model://ax_description/worlds/planned/textures/<파일>`이다.
  - `robot_test.launch.py`가 ax_description share의 상위 폴더를 `GZ_SIM_RESOURCE_PATH`에 넣으므로 설치본에서 풀린다.
  - launch 없이 `gz sim`으로 직접 열면 `GZ_SIM_RESOURCE_PATH`에 `install/ax_description/share`를 넣어야 한다. 넣지 않으면 재질마다 오류를 내고 단색으로 동작한다.
- **재생성:** 구조는 단색 월드에서 고치고 기준 월드를 다시 만든다.
  - `--check`는 재생성 결과 일치·구조 차이 0·질감 파일 해시를 확인한다(`tools/tests/test_textured_world.py`).

  ```bash
  python3 tools/make_textured_world.py           # 단색 월드 → 기준(질감) 월드
  python3 tools/make_textured_world.py --check
  # 질감 이미지까지 다시 만들 때(빈 폴더에 생성한 뒤 textures/로 옮긴다)
  python3 tools/gen_textures.py src/ax_description/worlds/planned/ax_warehouse_plain.world <빈 폴더> \
    --ppm 220 --upright-ppm 512 --deck-ppm 256 --box-px 512 --sample-px 256 --format jpg --jpg-quality 92
  ```

  대상 모델 이름이 바뀌거나 늘면 질감·manifest도 다시 만든다. JPG 바이트는 OpenCV·libjpeg 버전에 따라 달라질 수 있다.
- **실행 확인(2026-11-12, headless, robot_2만):** `simulation.launch.py world:=planned/ax_warehouse.world`와 `world:=planned/ax_warehouse_plain.world` 모두 출발 자세 (−6.8, 0)으로 열렸고 질감 오류가 없었다.
  - 같은 5자세에서 두 월드의 앞·뒤 LiDAR 거리는 같았다(차이 0). 카메라 영상 전체 평균 밝기는 질감 월드가 약 4~10 % 낮았다(10장면, 바닥만 보면 약 21 %). RTF는 약 0.22로 같았다.
  - 근거: `log/world_swap_prep/gz_base2`, `log/world_swap_prep/gz_plain`(작성 PC 기록, Git 제외).
- **LiDAR 영향:** 같은 경로 주행에서 두 월드의 LiDAR 거리가 같았다(차이 0 m, RTF 약 0.22로 같음).
  - 근거: `log/b2_textured_world/20261112_074753/runs/20261112_093103/REPORT.md`. C 회차 1·2에서도 같은 자세 86·92쌍의 최대 차이가 0.0·0.055 mm였다(`log/b2_custom_warehouse/20261112_100617/option_c/REPORT.md`, 작성 PC 기록, Git 제외).
  - 같은 조건 S2 지도 작성의 위치 오차 차이(예: C 회차 1 단색 0.225 m, 질감 0.198 m)는 질감 효과가 아니다. 회차 간 SLAM 변동이다.
- B2 지도 작성 도구(`run_mapping_session.sh --world planned/ax_warehouse.world`)는 질감 월드로 실행하고, 그 월드 해시를 기록한다.
