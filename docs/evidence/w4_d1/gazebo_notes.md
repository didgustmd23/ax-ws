# W4 Gazebo 입력 단절과 복원

2026-11-23 Ubuntu 24.04·ROS 2 Jazzy에서 창고 월드와 `robot_2` 한 대를 사용했다. 시험마다 기본 주행 잠금 상태의 A4, B1 전처리, B2 AMCL·위치 감독기, Nav2를 독립 Gazebo 파티션에서 시작했다. B2의 map 출발점은 `(0, 0, 0)`, 목표는 P1 `(1.4, 0, 0)`이었다. D1에는 격리 시험용 배정 ID를 입력했다.

| 주입한 오류 | D1과 Nav2에서 관찰한 결과 | 입력 복원 뒤 |
|---|---|---|
| B1 전처리 중단 | Nav2가 목표를 수락한 뒤 필터링 스캔이 만료되어 D1이 보류를 기록하고 해당 UUID의 취소 결과를 수신 | B2와 양쪽 스캔이 회복되고 A4에서 결과 이후 새 정지 표본을 수신했다. 같은 보류 상태에서 일반 재전송이 거절됐다. [결과](gazebo_result.json) |
| B2 위치 노드 중단 | Nav2가 목표를 수락한 뒤 위치 상태가 만료되어 D1이 `LOCALIZATION_STALE`를 기록하고 해당 UUID의 취소 결과를 수신 | 위치 상태가 정상으로 돌아온 뒤에도 보류와 구동 잠금이 유지됐다. [결과](gazebo_b2_result.json) |

오류는 시험기가 직접 시작한 B1 또는 B2 프로세스 그룹을 잠시 정지시킨 뒤 같은 프로세스를 재개하는 방식으로 주입했다. 시험 중 Gazebo 시계와 A4는 계속 실행됐다. 두 조건 모두 Nav2 최종 상태가 `CANCELED`였고 A4는 `drive_allowed=false`였다. 이번 실행은 정지 중 명령의 취소와 복원 방어를 확인했다. 실제 주행 중 제동 거리와 D2/D4의 실배정·재승인에 따른 재출발은 통합 시험 항목이다.

초기 검사기 개발 중 lifecycle 서비스 기동 시점과 입력 상태 검사가 경합했다. Nav2 서버 세 개의 lifecycle 서비스를 확인하고, STARTUP 응답을 기다리는 동안에도 D1이 ROS 콜백을 처리하도록 수정했다. B1 시험의 Nav2 로그에서는 상위 Action의 취소 결과가 도착하기 전 `Failed to get result for follow_path in node halt!` 메시지가 관측됐다. 따라서 상위 결과와 별도로 최신 A4 정지를 대조한다.

## 재현

빌드한 작업공간에서 아래 두 명령을 차례로 실행한다. 각 명령은 빈 출력 폴더를 새로 만들고 로그·원장·JSON을 저장한다. `--domain`은 로컬에서 비어 있는 시험 도메인으로 지정한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 tools/check_w4_gazebo_recovery.py --domain 71 --outage b1 --output log/w4/d1_gazebo_b1
python3 tools/check_w4_gazebo_recovery.py --domain 71 --outage b2 --output log/w4/d1_gazebo_b2
```
