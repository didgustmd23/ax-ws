# 팀 통합 개발 실행

`tools/team_simulation.launch.py`에서 Gazebo, A2 구동, A4·B4 안전, B1 센서, B2 위치 추정, D1 Nav2,
A3·B3·C3·C4, D2·D3·D4, 관제, E1·E2를 묶는다. B2가 정해진 지도의 위치 추정을 활성화하면
Nav2와 작업 노드를 시작한다. 한 번의 실행에서 팀 구성에 같은 지도 revision과 D2 작업 토픽을 전달한다.

ROS 2 Jazzy 작업공간을 빌드하고 환경을 불러온 뒤 실행한다. D4 작업 상태 원장에는
`ax_d4`가 선언한 Python 의존성 `rfc8785`가 필요하다. C1은 로컬 `.venv-vision`이 있으면
해당 Python을 사용하며 `c1_python`으로 경로를 바꿀 수 있다.

```bash
ros2 launch tools/team_simulation.launch.py
```

격리된 팀 세션은 아래 명령으로 시작한다. 비어 있는 ROS 도메인, 로컬 DDS 탐색 서버, Gazebo 파티션을 확보하고
`sessions/gazebo-*/session.json`에 연결 정보를 기록한다. C1 가중치 파일이 있으면 rev3 입고 관측과 AX_1 카메라
설정을 생성한다. 카메라 검출을 끄려면 `c1_weights:=off`를 붙인다.

```bash
bash tools/run_four_robot_simulation_dev.sh --team --state-dir /tmp/ax-team-development k0_seconds:=300
```

`run-*/configuration.json`에서 실제 적용 지도, 로봇 설정, 모델 파일의 시작 시점 SHA-256과 관측 경로를 확인한다.
B2가 준비되면 Nav2를 로봇별로 활성화하며 `navigation_startup.json`에 결과를 기록한다.

4대 기동 확인에서는 기존 `fastdds_localhost_4robots.xml` 프로필과 로컬 Fast DDS Discovery Server를
사용했다. 별도 셸에서 서버를 시작한 경우 같은 ROS 도메인에서 `RMW_IMPLEMENTATION`,
`FASTRTPS_DEFAULT_PROFILES_FILE`, `ROS_DISCOVERY_SERVER`를 설정한 뒤 런치한다.

기본 초기 자세는 창고 월드의 스폰 위치와 채택 지도의 초기 좌표 변환으로 계산한다.
별도 지도를 쓸 때는 `map_yaml`, `map_revision`, `initial_poses`를 함께 지정한다.
`initial_poses`는 `robot_1=x,y,yaw;robot_2=x,y,yaw` 형식이다. `robot_ids`에 들어 있는 모든 로봇을 채운다.
Gazebo 기본 창고 지도는 rev3이며, 관제는 로컬 포트 18780에서 제공한다.
`state_dir`를 지정하면 D2·D3·D4·D1 데이터가 한 경로에 저장된다. 새 시연은 새 경로에서 시작한다.

| 구성 | 런치 인자 |
|---|---|
| C1 검출·C2 자세 추정 | C1은 로컬 W4 갈색 상자 가중치가 있으면 자동으로 사용한다. `c1_weights:=off`로 끄거나 별도 경로를 지정한다. `c2_params_file`은 `c1_robot_id`의 같은 카메라를 사용해야 한다. |
| D1·D3 주행 | 기본 rev3는 B3 영역과 D3 허가 정책을 자동 생성합니다. 사용자 지도에는 `regions_file`과 `grant_policy_file`을 함께 지정합니다. 4대 주행을 켤 때는 `enable_sim_drive:=true`와 로봇별 안전 프로필을 사용합니다. |
| A3·C4 실제 Gazebo 조작 | `enable_sim_arm:=true`, `live_file`, `arm_retraction_profiles_file`, `a3_goal_inputs_file`, `c4_verified_trajectories_file`, `sim_cargo_geometry_file`, `sim_placement_file`. |
| D2 입고·재고 | `intake_file`에 live 카탈로그와 같은 등록 지점 revision을 지정한다. 접수와 live 실행기는 같은 원장과 실행기를 사용하며 접수 작업은 QUEUED로 등록된다. |
| E1 중앙 계획·E2 후보 의견 | `e1_team_id`, `e1_model_id`, `e1_predicates_json`. D4가 기록 전용 개발 토픽으로 관측과 결정을 전달한다. |
| K0·E4 기록 | `k0_seconds`로 독립 관측을 수집한다. `python3 tools/report_team_advisory.py <state_dir>`로 D4 기록을 요약한다. |

## 준비된 신규 입고 작업의 자동 배정

Gazebo 주행·팔과 `intake_file`을 함께 켜고 `intake_assignments_file`에 작업별 배정 입력을 지정한다.
아래 명령은 접수된 작업의 배정 입력과 실행 ID를 D2 원장에서 읽어 출력한다.

```bash
python3 tools/describe_intake_handoff.py <state_dir>/d2.sqlite <task_id> robot_1 robot_2
```

출력의 `assignment_record` 안에 있는 작업별 항목을 배정 파일에 합친다. `handoff_steps`의 A3 실행 ID에
맞춰 두 목표 자세와 예산을 준비하고, PICK·PLACE 실행 ID를 C4 검증 궤적 파일에 추가한다.
각 JSON을 갱신할 때는 같은 폴더에서 임시 파일을 만든 뒤 교체한다. C4는 이전 궤적을 보존하는 추가만
받는다. D2는 작업·지도 revision, 대상 물체, 운송 로봇 프레임, 예산, 목적지 배치 범위, 로봇 준비 및
중복 배정을 확인한 뒤 배정을 원장에 기록하고 기존 실행 흐름으로 시작한다.

관측만으로 후보 자세와 충돌 검증 궤적을 만드는 작업은 남아 있다. 운영 ASSISTED는 개발 기록 경로와
별개인 인증·권한·실행 판정 계약을 사용한다.

### C2 관측과 C3 후보 연결

AX_1 카메라의 C2 설정과 `gazebo_surface_evidence_dir`을 함께 지정하면 C3가 실제 관측을 재사용한다.
근거 디렉터리에는 관측 ID를 파일명으로 한 `<observation_id>.json`을 원자적으로 추가한다.

- `simulation_only`, `source_id`, `source_session_id`, `revision`은 Gazebo 사용 범위와 C2 메시지의 출처를 지정한다.
- `association`은 C2 `TargetAssociation` 필드에 대응한다. `metadata`는 `target_association`을 제외한 C2 `AdapterInputs`의 각 필드에 `{value, source}`를 제공한다.
- `frame`은 `observed` 또는 `transformed`, `path_frame_id`는 선택한 기하의 frame, `constraints`는 C3 `Constraints`의 설정이다.
- `checked_paths`는 외부에서 검증한 접근·목표·이탈 자세(`approach`, `target`, `retreat`, 각각 `position`과 `orientation`)를 `reachable`, `collision_free`, `evidence_ref`와 함께 제공한다.

C3는 일치하는 근거를 최대 1초 기다린 뒤 관측과 확인된 경로에 맞는 후보만 게시한다.
입고 자동 배정과 함께 켜면 D2는 신선한 C3 후보가 준비된 출발 집기 자세와 일치하는 작업만 배정한다.
팔 실행에는 기존 A3 예산과 C4 검증 궤적이 계속 필요하다.

### Gazebo 상자 자동 대조

`gazebo_association_boxes`를 지정하면 C3가 수동 `association` 기록 대신 D2 재고와 Gazebo 모델 자세에서
관측 대상의 등록 ID를 확인한다. 기본 rev3 창고, D2 입고, C2의 `target_frame=map`과 C3 경로 근거가 필요하다.
설정의 `objects` 키는 D2 등록 물체 ID, `entity`는 Gazebo 모델 이름이다. 이 모드는 Gazebo 모델의 원점이
상자 중심인 직립 상자를 대상으로 한다. 카메라에서 혼동할 수 있는 같은 클래스의 상자는 목록에 함께 적는다.

```yaml
simulation_only: true
world: ax_test
map_revision: 3
objects:
  box-registered-id:
    entity: box_model_name
    class_id: box
    size_xyz_m: [0.2, 0.2, 0.2]
```

C3는 관측 시각에 가까운 Gazebo 자세와 윗면의 위치·크기·법선을 비교한다. 같은 클래스의 여러 모델이
일치하거나, 필요한 모델의 자세를 확인할 수 없거나, 출발 지점 재고와 ID가 일치하지 않으면 보류한다.
자동 대조를 켠 경우 경로 파일에는 대상 `metadata.object_id`를 유지하고 `association`, `metadata.normal_outward`,
`metadata.confidence`는 생략할 수 있다. 접근·집기·이탈 경로 검증 데이터는 계속 필요하다.

`gazebo_candidate_drafts_dir`을 사용하면 경로 검사가 아직 없는 관측도 로봇별 최신 기하 초안을 저장한다.
상자 설정의 `draft_planning`에 `mass_kg`, `suction_suitable`, `flatness_definition`, `allow_axis_ambiguous`,
`constraints`를 설정하면 수동 관측 파일 없이 Gazebo 상자 대조에서 이 초안을 만들 수 있다. 일반 C3 후보 토픽에는
검사를 통과한 후보만 게시한다. 장면 캡처에 `candidate_geometry_draft_file`을 주면 같은 시점의 장면을 기록하고,
팔 계획 도구는 이 초안의 후보를 관절 한계와 제공된 충돌 형상으로 차례로 선별한다.

### 팔 궤적 초안 생성

```bash
python3 tools/plan_gazebo_arm_path.py arm_request.json > arm_draft.json
```

Gazebo가 실행 중이면 `python3 tools/capture_gazebo_arm_scene.py scene_profile.json > arm_request.json`으로
대상 AX_1의 정지한 관절 상태와 창고 모델 자세를 받는다. 프로필에는 `simulation_only`, `robot_id`, `world_file`,
`map_info_file`, `contact_model`과 계획에 사용할 후보 또는 자세를 넣는다. `use_live_candidate: true`인
map-frame PICK은 현재 물체의 C3 후보를 읽는다. 설치 후 생성한 주변 모델은 `scene_entities`에 모델 이름과
모델 기준 `position`, `orientation`, `size_xyz_m`를 명시한다. 운송 로봇의 적재함을 다룰 때는 이 목록에 운송
로봇 충돌 외곽을 넣고 `frame_id`를 해당 로봇의 `cargo_link`로 잡는다. 캡처는 움직이는 물체가 멈추고 모델과
관절 시각이 가까워질 때까지 기다리며, 권한 요청이나 제어 명령을 보내지 않는다.

입력은 `simulation_only: true`, `frame_id`, 정지한 로봇의 `base_pose`, 순서가 `ARM_JOINTS`인
`start_positions`, 같은 프레임의 `obstacles`를 사용한다. 장애물은 이름별 위치·quaternion·`size_xyz_m`이고,
`tcp_payload`는 TCP를 기준으로 표현한 상자다. 자세는 `position: [x,y,z]`와 `orientation: [x,y,z,w]`를 사용한다.

- `waypoints`로 이동 자세와 구간별 `carrying`을 지정할 수 있다.
- `candidate_snapshot`과 `candidate_id`, `robot_id`, `scene_revision`, `constraint_version`을 지정하면 C3 후보에서 접근·접촉·이탈 경로를 계산한다. `approach_m`, `retreat_m`에는 해당 C3 제약의 값을 넣고, `execution`에는 C4 실행 ID·물체 ID·`PICK`/`PLACE`를 지정한다. 이탈 초안은 공구 상태가 바뀐 뒤에 사용할 별도 경로로 출력한다.

도구는 URDF 관절 한계, 표본별 자기 충돌, 제공한 정적 장애물과 운반 상자의 겹침을 검사해 시간값과
관절 자세를 만든다. 접촉 대상으로 모델링할 물체와 피해야 할 장애물을 입력에서 명시적으로 구분한다.
출력은 검토용 초안이며 `approved: false`로 유지된다. 움직이는 장애물, 전체 월드 형상 누락, 표본 사이
충돌, 공구 전환 이후 실행은 Gazebo 통합 검증에 포함해야 한다.

`tools/assemble_gazebo_intake_draft.py`는 작업 설명 JSON, 하위 C4 실행별 계획 요청 JSON, 이미 발급된 예산을
한 작업 분량의 배정·A3 목표·C4 초안으로 묶는다. C4 초안의 `approved`는 `false`로 유지된다.
이탈 실행을 포함한 검증 카탈로그가 준비되면 통합 런치에 `execute_post_contact:=true`를 추가한다.
이 모드는 카탈로그의 접촉 종료 자세와 이탈 시작 자세가 일치하고 현재 조작·운송 로봇 TF가 카탈로그의
map 자세에 맞을 때만 보호 실행을 요청한다. 접촉 성공 확인 뒤 이탈하고, 이탈이 중단되면 해당 집기·놓기를 재시도하지 않는다.

장면 캡처에 `--session-file <session.json>`을 주면 해당 세션의 로봇 목록, DDS, Gazebo 파티션을 사용한다.
정지한 주변 AX_1의 관절과 AX_2의 몸체 형상도 기록한다. 검증을 마친 초안을 개발 입력에 반영하려면 아래 도구로
초안과 K0 기록의 SHA-256, 해당 C4 실행 네 건의 독립 관측 성공을 확인한다. 검증 JSON에는 `scope`,
`draft_sha256`, `k0_sha256`, `result`, `evidence_id`, `verified_execution_ids`가 필요하다.

```bash
python3 tools/install_verified_gazebo_intake.py draft.json verification.json observations.jsonl /tmp/ax-intake-inputs
```

### Gazebo 입고 관측 자동 발행

`gazebo_receipt_profile`을 지정하면 Gazebo 상자가 등록 입고 구역 안에서 정지한 뒤 D2에 관측을
보낸다. 프로필은 `simulation_only: true`, `world: ax_test`, `map_revision: 3`, 등록 입고 ID별 map 기준
`zones`(`<입고 ID>: [[xmin,xmax],[ymin,ymax],[zmin,zmax]]`), 등록 물체별 `objects`(`entity`, `object_class`,
`size_xyz_m`)를 담는다. 이 경로는 관측 출처를 `GROUND_TRUTH`로 유지하며 작업 생성 여부는 D2 입고 규칙이 판단한다.
`intake_file`을 생략하면 런치가 같은 카탈로그를 공유하는 입고 파일과 빈 D2 작업 파일을 만든다. 기본 목적지는
`station_src`에서 `station_dst`, `station_src_b`에서 `station_dst_b`이며 프로필의 `destination_rules`로 지정할 수 있다.

`transporter_first_at_destination:=true`를 켜면 목적지에 운송 로봇을 먼저 보내고, 도착 결과·실제 정지·적재 유지
근거가 확인된 뒤 조작 로봇을 보낸다. 두 차체가 동시에 인계 위치에 접근하는 경우와 비교할 개발용 옵션이다.

## Gazebo 2대 운반 시나리오

```bash
python3 tools/run_team_transport.py /tmp/ax-team-transport
```

새 출력 경로를 사용합니다. 실행 도구가 격리된 ROS 도메인과 Gazebo 파티션을 확보하고 초기 자세,
A4 안전 프로필, D3 정책, 상자, D2 작업, A3 입력과 C4 궤적을 준비합니다.
Gazebo Harmonic Python 바인딩과 SciPy가 필요합니다.
K0가 운반을 독립적으로 관측하고 결과를 `result.json`에 기록합니다.

### 개발 Agent 보안과 기록

```bash
python3 tools/provision_team_agent_security.py /tmp/ax-team-security --gazebo-plant --sign
ros2 launch tools/team_simulation.launch.py agent_keystore:=/tmp/ax-team-security/keystore agent_plant_enclave:=/ax/gazebo_plant
```

처음 생성하는 로컬 디렉터리를 사용한다. 중앙 Agent, D4, 로봇 Agent마다 다른 자격 증명과 토픽 권한을
생성한다. Gazebo 장치들은 개발 전용 공유 enclave를 사용하며 Agent 제안 토픽 권한은 Agent별 enclave에만
부여한다. 사용자가 마련한 장치 정책은 `--plant-policy`로 함께 서명할 수 있다.
공개 설계 및 사용법은 [ROS 2 접근 제어 문서](https://repo.test.ros2.org/en/jazzy/Tutorials/Advanced/Security/Access-Controls.html)를 따른다.

`tools/report_team_advisory.py`로 D4 추론 상태 전이·결정, D2 원장 완료 상태, K0가 독립 관측한 Action 종료를
확인할 수 있다. 이 기록은 개발 ADVISORY 실행을 정리한다.

팀 실행 중 `tools/set_gazebo_agent_mode.py <session.json> off` 또는 `advisory`로 개발 모드를 바꾼다.
SROS2 세션은 `--keystore`에 실행 때 사용한 키 저장소를 준다. `d4_budget_store`는 기존 W5 원장의 읽기 전용
조회에 연결한다. AX_1은 현재 작업의 C3 후보를, AX_2는 현재 배정의 위치 추정과 적재 상태를 근거로 의견을 남긴다.

| 기능 | 실행 인자 |
|---|---|
| B2 위치 이상 진단 | `b2_anomaly_model_file`, `b2_diagnostics_dir` |
| A4 제어 진단 수집 및 모델 적용 | `record_a4_diagnostics:=true`, 로봇별 모델 파일을 담은 `a4_diagnostic_models_json` |
| B3 전방 카메라 검출 | `b3_weights`, `b3_robot_id` |
| C3 후보 순위 | `c3_ranking_model_dir` |
| D2 주행 구간 예상 시간 표시 | `eta_model_dir`, `eta_catalog_file` |

B2와 A4 진단 점수는 기존 안전 기준과 독립적으로 기록한다. C3 순위 및 D2 예상 시간이 모델을 사용할 수 없으면
기존 규칙과 기준 시간으로 돌아간다.
