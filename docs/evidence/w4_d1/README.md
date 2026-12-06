# 이종수 W4 주행 복구 검증

ROS 2 Jazzy 환경에서 입력이 끊긴 주행을 취소하고, Nav2 결과와 정차를 확인한 뒤 상위 재승인을 받아 같은 목표를 다시 실행하는 흐름을 시험했다.

| 시험 | 조건 | 관측 결과 |
|---|---|---|
| Nav2 재계획 | 실제 Nav2 플래너 2개에 모의 지도·TF·스캔 제공. 벽으로 지도를 가로막은 뒤 같은 실행에서 벽을 제거 | 두 로봇 모두 막힌 동안 `NO_VALID_PATH` 및 빈 경로. 장애물 제거 뒤 같은 목표까지 각 78점 경로, 끝점 오차 0 m. [결과](planner_recovery.json) |
| 취소 후 재승인 | 격리 도메인의 모의 Nav2·B2·A4 및 시험용 D 승인 | 입력 회복만으로는 보류 유지. 종료 뒤 새 A4 정차·구동 허가, D의 보류 해제·예산을 확인한 뒤 새 UUID로 한 번 재전송. 도착 후 새 정차 표본 확인. [결과](transport_recovery.json) |
| 프로세스 재시작 | 전송 당시 UUID만 저장한 후 클라이언트를 새로 생성 | 기존 UUID로 Nav2 종료 결과를 회수했고 목표 중복 전송은 0회. [검사 코드](../../../tools/check_d1_navigation_transport.py) |
| Gazebo 센서 단절 | 실제 Nav2 목표 수락 후 B1 센서 입력을 일시 중단하고 복원 | D1이 `FRONT_STALE`로 보류했고 Nav2가 취소됐다. 센서 복원 뒤 A4 정차를 확인했고 재승인 없는 출발은 거절됐다. [관측 결과](gazebo_result.json) |
| Gazebo 위치 단절 | 별도 실행에서 실제 Nav2 목표 수락 후 B2 위치 발행을 일시 중단하고 복원 | D1이 `LOCALIZATION_STALE`로 보류했고 Nav2가 취소됐다. 위치 복원 뒤 새 A4 정차 표본을 확인했고 재승인 없는 출발은 거절됐다. 두 시험 모두 구동 잠금 상태에서 진행했다. [관측 결과](gazebo_b2_result.json) |

## 2026-11-29 실제 주행 중 복구

WSL Ubuntu 24.04·ROS 2 Jazzy의 격리된 헤드리스 Gazebo에서 `robot_2`와 Regulated Pure Pursuit를 사용했다. 역할별 정지 설정을 사용하고 영역·자세·배정은 시험용 근거로 구성했다. 목표는 P1(map `1.4, 0.0, 0.0`)이었다.

| 단계 | 관측 |
|---|---|
| 주행 중 B1 단절 | odom 기준 0.252 m 이동 후 B1 프로세스 그룹을 일시 정지했다. D1은 `FRONT_STALE`로 보류했고 최초 목표 UUID `23e049c5cabb431c995fe40309178d4c`는 `CANCELED`였다. |
| 취소 후 정차 | 새 A4 `STOPPED` revision 606, sim 14.497 s를 확인했다. |
| 입력 복원 | 입력 정상 및 주행 허가가 복구돼도 미승인 목표 전송은 거절됐다. 재승인 전 2초 동안 odom 이동량은 0 m였다. |
| 시험용 재승인 | 보류 해제와 1회 재시도 예산을 제공했다. 새 UUID `0c22338e8fbf467a959b2e354a8740db`로 같은 목표를 재전송했고 Nav2 `SUCCEEDED` 및 D1 `ARRIVED`를 받았다. |
| 도착 후 정차 | 새 A4 `STOPPED` revision 1024, sim 26.395 s를 확인했다. 출발점 대비 odom 변위는 1.302 m였다. |

D1 회귀 시험 23개도 통과했다. 실제 D2/D4의 보류 해제·재승인 발급은 팀 통합 시험으로 남는다.

### 재현

워크스페이스 루트에서 ROS 및 설치 환경을 불러온다. 모의 통신 시험은 다른 노드가 없는 전용 ROS 도메인에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 -m unittest discover -s tools/tests -p 'test_d1_navigation*.py'
ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tools/check_d1_navigation_transport.py
```

재계획 시험은 두 터미널에 같은 빈 도메인과 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 설정한 뒤 실행한다.

```bash
# 터미널 1
ros2 launch ax_navigation navigation.launch.py
# 터미널 2
python3 tools/check_w2_navigation.py --scenario blocked_then_clear --output log/w4/d1_replan.json
```

실제 D2/D4가 발급한 승인으로 움직이던 로봇을 정지·재출발시키는 절차는 팀 통합 시험으로 남는다.
Gazebo의 B1·B2 단절 시험 명령과 Nav2 로그 해석은 [Gazebo 시험 기록](gazebo_notes.md)에 있다.
