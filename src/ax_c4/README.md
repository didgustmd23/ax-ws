# C4 ManipulateObject Action 서버

## 역할

`ax_c4`는 기존 `ManipulateObject` Action을 받아 PICK/PLACE 실행 순서를
관리한다. C4는 팔 제어기를 직접 호출하지 않는다. 팔 궤적은 A4
`ProtectedArmTrajectory` Action으로, 흡착·해제는 A2 `ToolCommand` Service로
요청한다.

## 안전 경계

- A3 lease가 허용되지 않으면 물리 명령을 시작하지 않는다.
- 같은 `execution_id`의 활성 Goal은 중복 실행하지 않는다.
- 같은 실행 ID의 완료 결과는 재사용하고, 인자가 다르면 거절한다.
- 부착·해제 Service의 `accepted=true`는 완료가 아니다.
- `AttachState`가 최신·유효하고 대상 물체와 일치할 때만 PICK/PLACE 결과를 확정한다.
- 취소 시 새 하위 명령을 만들지 않으며 자동 RELEASE를 하지 않는다.
- 공통 계약에 없는 IK·충돌 회피·차체 이동은 구현하지 않는다.

## 개발용 모의 실행

실제 C2/C3 후보와 A3/A2/A4 서버가 아직 연결되지 않은 환경에서는 다음처럼
모의 응답을 사용할 수 있다.

```bash
ros2 run ax_c4 manipulate_object_server --ros-args \
  -p robot_id:=robot_1 -p mock_execution:=true
```

모의 실행은 테스트 목적이다. 실제 조작 성공이나 Gazebo 통합 완료를 의미하지
않는다. 운영 모드에서는 계약에 정의된 궤적 제공자가 연결되지 않으면
`TRAJECTORY_UNAVAILABLE` 또는 하위 노드 unavailable 오류로 종료한다.

## D2 작업 상태 검증 범위

C4는 `/ax/fleet/tasks`의 `GroupTaskList` 계약을 받아 작업 ID·인계 세대·상대
로봇 배정·유효기간을 검증한다. 실제 ROS2 Action 검증에서는 계약 메시지를
해당 운영 토픽에 주입하여, 일치하는 D2 작업은 허용하고 상대 로봇 불일치·정보
없음·만료 상태는 거절하는 동작을 확인했다.

위 검증은 D2 계약과 C4의 실제 Action 경계를 확인하기 위한 테스트용 계약 메시지
하네스 기반이다. 현재 개발 D2의 `/ax/dev` 토픽을 실제 운영 D2가 발행하는
`/ax/fleet/tasks`에 연결한 종단 운영 연동까지 완료했다는 뜻은 아니다.

## 구현 상태

- 구현: Goal 검증, PICK/PLACE 상태 흐름, 중복·lease·예산·취소 처리,
  A4 Action과 A2 Service 호출, AttachState 검증, ToolHoldState 발행,
  D2 작업 상태의 계약 기반 상대 로봇 검증
- 운영 통합 검증 항목: C2/C3 후보 검증·IK·충돌 회피, 운영 D2 작업과
  A3 권한·D4 예산 원장의 연동, 승인된 작업 궤적을 사용하는 전체 이송

## 검증된 팔 궤적 입력

`verified_trajectories_file`을 지정하면 실제 모드의 C4가 상위 작업에서 생성한 실행 ID별로
검증된 궤적을 찾는다. `team_handoff.launch.py`에서는 `c4_verified_trajectories_file`로
같은 파일을 지정한다. JSON 최상위에는 `approved: true`와 `executions`를 둔다.
각 실행에는 `object_id`, `operation`(`PICK` 또는 `PLACE`), `target`
(`frame_id`, `position`, `orientation`), `joint_names`, `start_positions`,
`points`(`time_ms`, `positions`, 선택 `velocities`)를 설정한다.

대상 좌표·물체·작업 종류가 정확히 일치하고, 새 관절 표본이 검증된 시작 자세에
가까우며 정지했을 때 기존 A3 lease와 A4 보호 Action 경로로 전달한다. 궤적 파일에는
해당 작업 환경에서 별도로 검증된 경로를 넣는다. C4는 파일의 관절값으로 IK나
충돌 경로를 새로 계산하지 않는다.
실행 중에는 상위 시간 예산과 A3 lease를 계속 확인하고 필요할 때 lease를 갱신한다.
A3 응답의 유효 시간은 해당 요청을 보낸 단조 시각부터 계산한다.
A2 명령 전에는 빈 공구 또는 대상 물체의 보유 상태를 확인하고, 명령 뒤에는
같은 소스 세션의 새 AttachState revision으로 결과를 확인한다. 관절 상태와
AttachState의 물리 시각이 /clock을 앞서 도착하면 확인 가능한 표본을 기다린다.
A2의 같은 세션에서 새 증거가 이어질 때만 보유 상태를 갱신한다. 새 증거가
끊기면 보유 상태는 기존 TTL에 따라 UNKNOWN이 된다.
