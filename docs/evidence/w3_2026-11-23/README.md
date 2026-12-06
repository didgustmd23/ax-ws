# 이종수 W3 검증 기록 — 2026-11-23

기준은 `main b2816cb`와 로컬 D1 실행 관리·입력 감시 변경이다. WSL Ubuntu 24.04의 ROS 2 Jazzy에서 별도 작업공간, ROS 도메인, Gazebo 파티션을 사용했다.

## D1 주행·정차

- **초기 위치 정정.** 최초 시험에는 Gazebo world 출발 좌표 `(-6.8, 0, 0)`를 B2의 map 좌표 인자에 넣었다. 지도 revision 2의 개발 검증 기준에서 같은 출발점은 map `(0, 0, 0)`이다. 아래 최초 시험의 상태 표본은 보존하며 위치 일치의 근거로 사용하지 않는다.
- **정정 재시험.** 기본 창고 월드에서 `robot_2`의 Gazebo world 좌표가 `(-6.8, 0)`임을 [실측](map-fixed-world-pose.txt)했다. `initial_poses:=robot_2=0,0,0`으로 AMCL을 시작했고, 로그에서 `Setting pose: 0.000 0.000 0.000`, B2 `OK`, 초기 산포 확인용 새 추정 3개를 확인했다. 좌표 재시험에서 Nav2 활성화 서비스 응답은 확인하지 못했고 이동 목표는 보내지 않았다.

정정한 B2 실행 명령(시뮬레이터와 B1을 같은 시험 도메인에서 먼저 실행):

```bash
ros2 launch ax_localization localization.launch.py robot_ids:=robot_2 \
  map:="$PWD/src/ax_localization/maps/ax_warehouse/map.yaml" initial_poses:=robot_2=0,0,0
```

- **Nav2 활성화 재확인.** 별도 Gazebo 실행에서 같은 map 출발점을 사용했다. B2가 `OK`에 도달한 뒤 Nav2를 시작하고 lifecycle 관리 서비스에 STARTUP을 요청했다. [서비스 응답](map-fixed-nav-start.txt)은 `success=True`였고, manager 로그에서 controller·planner·BT navigator가 모두 활성화됐다. 초기 TF 조회의 시각 차이는 이후 해소됐다. 별도 CLI lifecycle 조회는 `Node not found`를 반환했다.
- 같은 실행에서 [A4 상태](map-fixed-a4.txt)는 유효한 출발점 `STOPPED`와 `drive_allowed=false`였다. `SAFETY_STOP`, `TRAVEL_POSE_UNVERIFIED`, `HANDOFF_LOCK`, `SIMULATION_DRIVE_DISABLED`가 남아 이동 목표는 보내지 않았다.
- **실제 지도·TF로 경로 계산.** 후속 격리 Gazebo 실행에서 B2 `OK`와 Nav2 활성화 뒤 `robot_2`의 현재 TF를 출발점으로 P1 후보(map `1.4, 0.0`)까지 `ComputePathToPose`를 요청했다. `GridBased`가 경로 자세 55개와 `SUCCEEDED`를 반환했다(`error_code=0`). 경로는 map 약 `(-0.001, -0.011)`에서 시작해 `(1.4, 0.0)`에서 끝났다. 같은 실행에서 A4는 `drive_allowed=false`와 위 네 가지 차단 사유를 다시 보고했다. 이동 Action은 전송하지 않았다.

- 관련 패키지 9개를 빌드했다. 실행 원장·입력 감시 단위 시험 15개와 모의 Nav2 통신 검사를 통과했다. 통신 검사에서 목표 UUID 일치, 중복 전송 방지, 수락 거절, 위치 손실 및 위치·전후방 스캔 만료 시 취소, 입력 회복 후 보류 유지를 확인했다.
- 초기 위치 정정 전 Gazebo 시험에서 기본 창고 월드와 `robot_2`를 실행하고 AX_2 정지 판정 역할 설정, B1 전처리, B2 AMCL·위치 감독기, Nav2를 연결했다. 지도 서버·AMCL·Nav2가 활성화됐고, B2 위치 상태가 `valid=true`, `OK`에 도달했다.
- A4 **Schema 2**는 실제 odom을 바탕으로 `valid=true`, `STOPPED`를 발행했다. 이 표본의 `drive_allowed=false`와 차단 사유는 `SAFETY_STOP`, `TRAVEL_POSE_UNVERIFIED`, `HANDOFF_LOCK`, `SIMULATION_DRIVE_DISABLED`였다.
- 같은 시험에서 전·후방 필터링 스캔을 수신했다. B4 표본은 위치와 두 센서를 유효로 표시했지만 전체 판단은 `SENSOR_STALE`로 이동을 차단했다.
- 남은 W3 통합 시험은 B4 정상 입력과 승인된 주행 자세·D2/D3 허가가 모두 갖춰진 상태에서 Nav2 목표를 보내고, 목표 도달 뒤 새 A4 정지 근거를 확인하는 것이다. 이번 시험에서 관측한 A4 정지는 출발점 정지다.

## C1 영상 수집 착수

- 기본 창고 월드의 격리된 실행에 0.2 m 시험 상자 `test_box`를 추가하고, 기존 수집기로 임시 Gazebo RGB-D 카메라를 사용했다. 수집기는 깊이로 보이는 상자 영역을 YOLO 라벨로 저장하고 종료 때 카메라를 제거했다.
- 결과는 작업공간의 `vision_data/box_w3_20261123/`에 있다. 학습 10장, 검증 5장, 평가 5장으로 나눴고, 상자 없는 표본은 각각 2장, 1장, 1장이다. 이미지와 라벨의 파일명 대응 및 양성 라벨의 클래스·정규화 값 범위를 확인했다.
- 초기 수집 범위는 단일 시험 상자와 가상 카메라다. 로봇 B1 카메라 영상, 다른 물품·실물 환경 수집, YOLO 학습은 별도 후속 작업이다.

## 2026-11-29 재확인

- C1: `vision_data/box_w3_20261123`의 학습 10장, 검증 5장, 평가 5장에서 이미지와 라벨 이름이 모두 일치했다. 음성 표본은 각각 2장, 1장, 1장이며, 양성 라벨의 클래스와 정규화 좌표 범위를 확인했다.
- D1: 격리된 Gazebo GUI 세션에서 `robot_2`와 충전소 두 곳을 확인했다. B1·B2·B3를 연결했고 B2는 초기 TF 대기 후 `OK`(revision 4)에 도달했다. B4는 초기 구간에 전·후방 스캔을 유효로 보고했지만 전체 상태는 `SENSOR_STALE`이었다. 이 B4 표본은 B2가 `OK`에 도달하기 전이다.
- B3는 현재 영역 파일을 미승인으로 읽었다. A4는 `drive_allowed=false`와 `SAFETY_STOP`, `TRAVEL_POSE_UNVERIFIED`, `HANDOFF_LOCK`, `SIMULATION_DRIVE_DISABLED`를 보고했다. 승인된 입력과 주행 허가가 확인되지 않아 P1 이동 목표는 전송하지 않았다. D1의 목표 도달·도착 후 정차 시험은 미완료다.

### 시험용 허가를 적용한 P1 주행

격리된 Gazebo에서 영역 설정 사본과 AX_2 시험용 자세 파라미터를 사용해 A4 주행 허가를 받았다. P1 목표는 map `(1.4, 0.0, 0.0)`이었다.

- GUI 시험은 주행 중 전방 스캔 만료(`FRONT_STALE`)로 D1이 취소했고, Nav2는 `CANCELED`를 반환했다.
- 헤드리스 재시험은 odom 기준 0.645 m 이동했다. Nav2 controller가 `Failed to make progress`를 보고했고 목표는 `ABORTED`였다. 결과 수신 이후 A4의 유효한 `STOPPED` 표본을 확인했다(revision 1328, sim 25.100 s, 결과 수신 sim 24.937 s).
- 시험용 허가 조건에서 목표 전송·실제 이동·실패 후 정차를 검증했다. P1 도착 성공과 도착 후 정차는 미검증이다.

### 경로 추종기 변경 후 P1 도착·정차 확인

DWB 재현 시험에서 A4/B4 주행 허용이 유지되는 동안 Nav2가 전진 속도 0과 낮은 좌우 회전 명령을 반복했다. A4의 구동 출력도 같은 명령을 따랐다. 경로 추종기를 Regulated Pure Pursuit로 바꾸고 전진 기준 속도 0.15 m/s와 costmap 충돌 예측을 적용해 같은 P1 목표로 헤드리스 Gazebo 시험을 다시 했다.

| 관측 | 결과 |
|---|---|
| 출발 조건 | B2 정상, 전·후방 스캔 유효, A4 주행 허용 |
| 목표 | `robot_2`, map `(1.4, 0.0, 0.0)`, UUID `39d14943a80f48ba8b91a2d657b45d45` |
| 도착 | Nav2 `SUCCEEDED`(4), D1 `ARRIVED`, 수신 sim 27.852 s |
| 이동 거리 | 오도메트리 기준 시작점 대비 1.292 m |
| 도착 후 정차 | A4 유효한 `STOPPED`, revision 880, sim 28.499 s |

이종수 W3의 C1 수집 착수와 D1 실제 주행·도착·정차를 개발 시험 범위에서 확인했다. 이 회차에는 격리된 영역 설정 사본·시험용 자세와 배정 ID를 사용했다. 운영 D2/D3의 허가 발급·종단 연결은 후속 통합 범위다.
