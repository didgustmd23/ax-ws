# 김성민 담당 ROS 시험 domain — 2026-12-07

사용자가 본인 시험의 domain 범위를 정하기로 한 지시에 따라 기본 범위를 **10~19**로 정했다.
이 값은 실제 로봇·Gazebo 실행 domain이나 기능 계약의 승인 값이 아니다.
기존 고정 시험 배정 60~69, 80~99, 101~140 및 팀 시뮬레이션 141~231과 분리한다.
전역 네트워크의 독점 사용을 보장하는 배정은 아니므로 실행할 때마다 충돌 검사가 필요하다.

## 예약과 충돌 처리

`tools/tests/kim_ros_test_domain.py`가 공용 `ros_test_domain.reserve_domain`으로
범위 안의 빈 번호를 잠금 예약한다. 같은 domain을 사용하는 로컬 프로세스도 검사한다.
그다음 공용 그래프 탐색 코드를 별도 프로세스에서 실행해 기존 노드와 `/ax/` 서비스를 검사한다.
탐색 프로세스 실패·시간 초과·이름 충돌은 빈 공간으로 취급하지 않고 시험을 중단한다.
실패하면 잠금을 반환하며, 정상 종료 후에도 이전 환경 변수와 예약을 복원한다.
기본 domain 0으로 되돌려 실행하거나 팀 시뮬레이션 범위로 대체하지 않는다.

사용자가 필요하면 `AX_KIM_TEST_DOMAINS`로 1~99 안의 다른 범위를 명시할 수 있다.
알려진 다른 담당자의 고정 범위 60~69·80~99와 겹치는 값은 거절한다.
범위 변경은 이 문서에도 기록하고, 실제 사용 현황을 다시 검사해야 한다.
시험 노드는 LOCALHOST 탐색을 사용한다. 다른 호스트와의 실제 공동 통합은 별도 환경이다.

## 기존 24개 시험의 구성

ROS 없이 실행하는 7개:

- `test_a3_b3_launch_configuration.py`: 잘못된 로봇·모델·지도 설정 거절 1개.
- `test_a3_runtime_authority_ledger.py`: 중복·철회·만료·CONTINUE·저장 중 만료·동시 처리 6개.

격리 ROS 시험 17개:

- `test_c3_candidate_order_review.py`: 후보 최신성·중복·동시 처리 8개.
- `test_a3_runtime_authority_ros.py`: A3 실제 서비스와 배정 응답 연결 1개.
- `test_a3_d4_handoff_ros.py`: 시험용 D4 응답 중단·복구와 권한 차단 1개.
- `test_a3_b3_team_launch.py`: 두 로봇 A3/B3 실행 경로·초기 거절 1개.
- `test_b3_b4_handoff_ros.py`: B3와 변경하지 않은 B4 코드의 연결 3개 × 로봇 2대 = 6개.

단위 시험 본문과 기대값을 옮겨 분리했으며, 원래 파일에 같은 클래스를 남기지 않았다.
도우미의 추가 단위 시험은 별도이며 기존 24개 수에 포함하지 않는다.

## 실행

Ubuntu에서 해당 저장소로 이동하고 ROS 및 현재 설치본을 source한 뒤 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/freem/ax_main_install/setup.bash
python3 tools/tests/run_kim_domain_checks.py
```

실행기는 파일별 독립 Python 프로세스로 실행하여 ROS context 잔여 상태를 분리한다.
기본 결과 위치는 `docs/reports/kim_domains_20261207/`이며 로그, JUnit XML,
`summary.json`, domain 예약·해제 기록 `domains.tsv`를 남긴다.
실패·건너뜀을 성공으로 계산하지 않는다. 테스트 코드는 `tools/tests`에만 둔다.

## 검증 한계

A3/D4 시험의 D4 응답, B3/B4 시험의 위치·거리 입력, C3의 IK·충돌 판정은 시험용이다.
B4 자체는 원본 코드를 사용하지만 실제 Gazebo 경계·실제 로봇 정지·전체 C4 조작 완료의
근거로 바꾸어 해석하면 안 된다. 다른 담당자의 소스·공통 계약·영역 승인 값은 변경하지 않는다.
