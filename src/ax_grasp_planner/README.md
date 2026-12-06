# C3 집기 후보·기본 순위 — 김성민 W3

관측 표면에서 흡착 공구의 중심·주변 후보와 접근/이탈 pose를 계산하는 규칙 기반 라이브러리다.
실제 팔 실행·물체 검출·3D 자세 추정·학습 모델은 구현하지 않는다. 다른 담당자 소스와 공통 타입은 변경하지 않았다.

## 입력과 내부 API

`Surface`는 C2가 실제 관측에서 제공해야 한다: robot/object ID, scene_revision, stamp, frame,
표면 중심·바깥 법선·폭 방향 접선·폭/깊이, 신뢰도, 흡착 가능 표면 여부·평탄도·질량.
`Constraints`는 검증한 공구 접촉 폭/깊이·허용 질량·접근/이탈 거리·여유·유효기간·제약 버전이다.
공구 크기는 A1/A2와 합의한 값을 전달한다. 이 라이브러리에 실물 공구 성능을 임의로 넣지 않는다.

```python
plan = plan_candidates(surface, constraints, now_s,
                       reachability=actual_ik_check,
                       collision=actual_approach_target_retreat_check)
selected = select_candidate(plan, now_s,
                            scene_revision=current_scene_revision,
                            constraint_version=current_constraint_version,
                            reachability=actual_ik_check,
                            collision=actual_approach_target_retreat_check,
                            preference=preference_from_accepted_c4_goal)
```

- 도달 검증기는 5축 관절 한계·방향 제약을 포함한 실제 IK 판정을 수행해야 한다.
  접근·목표·이탈 pose 모두 True이어야 하며, 충돌 검증기는 그 사이 전체 경로를 검사해야 한다.
- 검증기 없음·예외·False·미확인은 유효 후보가 아니다. 거리만으로 reachable=true라고 하지 않는다.
- 흡착 헤드 전체 접촉 크기와 가장자리 여유가 표면에 들어가는 후보만 생성한다.
- 중심 우선의 규칙 점수로 정렬하고, XGBoost가 없으므로 success_probability=-1이다.
- 선호는 현재 집합/장면·등록 후보일 때만 우선 검토하며 현재 도달·충돌 검사를 다시 통과해야 한다.
  오래되거나 부적합한 선호는 기본 순위로 대체한다. 후보가 없으면 None/사유를 반환한다.
- 좌표 약속: 표면 normal은 바깥 방향, TCP +Z는 표면으로 접근하는 방향(-normal)이다.
  실제 `epick_tcp` 보정·접촉 위치 변환과 이 약속은 A1/A2/C4와 통합 전에 확인해야 한다.
  다른 축을 쓰는 공구를 이 후보로 바로 실행하면 안 된다.

## 후보 게시

`CandidatePublisher.publish_plan(plan)`은 실제 C2/C4 연결부가 호출하는 내부 API다.
출력은 기존 `/ax/<robot>/manipulation/candidates` CandidateSetList이다(STATE QoS, 1Hz).
각 후보의 tool_target·rule_score·success_probability·reachable/collision_free를 게시한다.
접근/이탈 pose는 내부 Candidate에 있으며 공통 메시지에 필드를 임의 추가하지 않았다.
동일 관측 재게시로 벽시계 기한을 늘리지 않고, 오래된 후보는 무효 상태로 게시한다.
만료 후보는 새 후보 접수 전과 주기 발행 후에 활성 저장 공간에서 회수하므로, 8개가 모두
만료됐을 때 9번째 물체도 접수할 수 있다. 주기 발행에서는 만료 사유를 한 번 게시한 뒤
다음 전체 목록에서 제거한다. 소비자는 과거 목록과 합치지 말고 최신 전체 목록으로 교체해야 한다.
회수해도 물체별 장면 버전·제약 버전·관측 시각과 내용 지문은 노드 세션 동안 임시 SQLite에
보존한다. 따라서 옛 버전은 거절하며 같은 결과를 재수신해도 만료 후보가 부활하지 않는다.
같은 버전·시각에 다른 내용이 오면 거절한다. 새 관측 결과는 정상 접수한다.
이력은 후보 본문을 저장하지 않고 SQLite 캐시를 제한해 메모리 증가를 줄이며, 노드 종료 시
임시 원장을 닫는다. 재시작하면 새 게시 세션으로 이력이 초기화되므로 세션 변경을 함께 처리해야 한다.
같은 물체의 기존 후보보다 장면 버전·제약 버전·관측 시각 중 하나라도 이전이면
`publish_plan`은 `ValueError`로 거절하고 기존 후보를 유지한다. 비교와 저장은 잠금으로 묶어
동시에 도착한 결과도 같은 기준을 적용한다. 버전 이력은 노드 실행 중 물체별로 관리한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash  # 작업공간에서 colcon build 후 실행
ros2 launch ax_grasp_planner candidate_publisher.launch.py robot_id:=robot_1 use_sim_time:=true
python3 tools/tests/test_c3_grasp_planner.py
python3 -m pytest tools/tests/test_c3_expiry_storage.py -q
python3 tools/tests/test_w3_contracts_ros.py
```

현재 C2 표면 snapshot의 공통 ROS 타입/Topic과 C4 내부 호출부가 아직 없으므로 새로운 입력 Topic을
발명하지 않았다. 노드를 단독 실행하면 NO_VALID_CANDIDATES이며 가짜 좌표를 생성하지 않는다.

2026-11-18 main 776773c의 C2 어댑터 결과는 내 `c2_handoff.prepare_c2_candidates` 또는
`CandidatePublisher.publish_c2_result`로 전달할 수 있다. 상대 C2 어댑터가 만든 `AdapterResult`와
명시적 제약·현재 ROS 정수 ns·도달/충돌 검증기를 받는다. C2 보류 사유·물체 ID·frame·원본 ns·출처를
보존하며 메타정보나 대상 대응 MATCH를 기본값으로 만들지 않는다. 내부 handoff 사유는 공개 계약 코드를 추가한 것이 아니다.
준비된 유효 후보만 기존 `publish_plan` 경로로 보내므로 버전·digest·용량·만료 검사를 우회하지 않는다.
보류 결과는 새 후보를 게시하지 않으며 기존 후보는 원래 TTL로 만료된다. 호출자는 보류를 성공으로 보거나
옛 후보의 재실행 근거로 쓰면 안 된다.
정수 ns로 수신 시점의 미래·만료를 먼저 검사하고 원본 ns는 결과에 남기지만 기존 Surface/Plan 및 후보 게시
경계는 여전히 float 초다. 이후 전체 버전 순서·출력 stamp까지 ns 정밀도를 보장하는 변경은 아니다.
최신 C2는 SurfaceObservation EVENT를 발행하며, C3는 아래 2026-12-06 수신 경로로 연결한다.
C2 adapt_message는 현재 소스 전용이다. 실제 C4 대응 판정·작업 문맥·IK/충돌 연결은 별도다.
검사·최신 A4 변경과의 연동 상태는 [main 776773c 점검](../../docs/guides/KIM_MAIN_776773C_REVIEW_2026-11-18.md)을 본다.

시험의 도달·충돌 검증기는 모의 함수다. 실제 IK·MoveIt·Gazebo 집기 성공을 검증한 것이 아니다.
손가락 집게 전략, XGBoost 학습·확률 보정, 실제 장애물 지도 연계는 이번 규칙 기반 흡착 범위 밖이다.
Gazebo에서는 `/clock`과 `use_sim_time:=true`를 함께 사용한다. 실제 시계를 쓰려면 입력 노드와
함께 `use_sim_time:=false`로 설정한다. launch는 C2 생산자나 실제 작업 문맥·IK·충돌 검증기를 생성하지 않는다.
사유 코드 9종의 뜻과 D-13 추가 제안은 [계약 인계 문서](../../docs/guides/C3_D3_CONTRACT_HANDOFF.md)에 정리했다.

## 2026-12-06 C2 표면 EVENT 수신

`CandidatePublisher`는 `/ax/<robot_id>/perception/surfaces`의
`ax_interfaces/msg/SurfaceObservation`을 EVENT(reliable, depth 50)로 구독한다.
새 메시지 타입이므로 실행 전 ax_interfaces와 내 패키지를 재빌드해야 한다.

경로는 `C2 Topic → C2MessageInput → C2 소유 adapt_message → prepare_c2_candidates → publish_plan`이다.
로봇·schema·출처·세션·revision과 정수 ns/header 일치를 검사하고, 역순·중복 EVENT·퇴역 세션을 거절한다.
출처·세션 이력은 크기를 제한한다. 후보 게시는 기존 버전·지문·TTL·8물체 상한 검사를 그대로 통과해야 한다.
외부 어댑터/작업 문맥 예외와 게시 실패는 진단에 남기고 ROS spin으로 전파하지 않는다.

노드 실행만으로 물체 대응이나 정상 근거를 만들지 않는다. 내부 dispatcher가 다음을 명시해야 한다.

```python
from ax_grasp_planner.c2_message_input import C2MessageContext
# C2 공식 모듈을 import할 수 있는 작업 환경에서 호출한다.
# node.configure_c2_input(context_provider, c2_surface_message.adapt_message)
```

context_provider(message)는 확인된 AdapterInputs와 Constraints를 가진 C2MessageContext를 돌려준다.
기본 frame은 transformed다. 등록 물체 ID·질량·신뢰도·바깥 법선 근거·현재 관측의 TargetAssociation,
실제 도달/충돌 검증기가 없으면 후보를 게시하지 않는다. 무관한 관측에는 None을 반환한다.
C2 adapt_message/c2_surface_adapter는 현재 설치 미지원이므로 이 내부 등록은 해당 C2 소스 모듈이
import 가능한 환경에서만 사용한다. 다른 담당의 설치 파일이나 어댑터를 복제하지 않았다.

기본 상태는 C2_CONTEXT_UNAVAILABLE이며 last_c2_result에서 이유를 확인할 수 있다.
이 진단 사유는 내부 API이며 공통 D-13 코드를 임의로 추가한 것이 아니다.
미연결 메시지나 보류 입력은 기존 후보의 수명을 갱신하지 않는다.
실제 대상 대응 판정기가 없으므로 현재 운영 환경에서 자동으로 정상 후보가 나오는 구성은 아직 아니다.
시험에서는 합성 작업 근거와 모의 IK/충돌 함수로 원본 C2 변환·실제 DDS 전달을 검증한다.
