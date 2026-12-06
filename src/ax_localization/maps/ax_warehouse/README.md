# 두 창고 월드(`planned/ax_warehouse.world`) 지도 — 채택 지도 revision 3 (개발용)

- **상태:** 2026-12-06 사용자 결정("B2만 지금 채택")으로 채택했다(`map_revision: 3`).
  - 도구 판정(`check_map_accuracy.py --criteria`, 개발용 [`acceptance_criteria_dev.yaml`](acceptance_criteria_dev.yaml), 운영·실물 기준 아님)은 `judgment: PASS`다.
  - 별도 검사 9개와 추가 검사 3개(4번 선반 잔상·상자 바닥 범위·충전 패드 주변)를 모두 통과했다(아래 [판정](#판정-개발용-기준)).
  - 채택은 개발용 지도 지정이다. 운영·안전 검증이나 Nav2 실제 주행 승인이 아니다([사용 범위와 한계](#사용-범위와-한계)).
- **작성 월드:** 12e1574의 기준(질감) 월드 `ed592550…`. 도착 창고 남쪽 4번 선반(world (19, −5.8) m)을 제거한 형상이다.
  - 이동 상자 2개(`sample_fit_medium_01` 0.30×0.25×0.24 m, `sample_reject_wide_01` 0.85×0.85×0.25 m, C1 학습용 갈색 상자)가 실제로 있다.
  - 두 상자는 두 LiDAR 평면(robot_2 앞 0.409 m·뒤 0.289 m) 아래다. 그래서 지도에 점유가 없고, 바닥 범위 셀은 모두 free다.
  - 단색 월드 `3feeba92…`는 LiDAR 관측 동등성을 실측하기 전까지 적용 보류다([해시 목록](applicable_worlds.yaml)).
- **AMCL 회귀:** revision 3 지도로 한 위치 추정 회귀는 아직 없다. 아래 이력의 revision 1·2 결과를 이 지도에 적용하지 않는다.
- **원 회차:** `log/b2_map_current/20261206_160142_rev3_candidate/run2_d171/session_base_dir/`(Git 제외). 평가 보고는 같은 폴더의 `B2_MAP_EVAL2.md`다.
  - robot_2 무부하. SLAM 입력은 B1 앞·뒤 `scan_filtered` 병합 스캔(`slam_mapping.yaml` `8507bb64…`, `scan_merge.py` `bb7754ce…`), slam_toolbox async.
  - 경로 `config/routes/ax_warehouse_full.yaml`(`f1236f68…`) 20경유점 completed, 관문 6개 자동 통과, 입력 사건 0건, RTF 0.92.
  - 같은 조건의 1회차(`run_d171`)는 경유점 17 부근 odom 만료 0.30 s 사건으로 멈춰 지도를 저장하지 않았다. 원인은 확인하지 않았다(아래 남은 일).
  - 채택은 같은 바이트의 평가 복사본 `…/eval/copy/run/`에서 했다(원 세션 73개 파일 해시 전후 일치). `map_info.yaml`의 `verification.result`는 그 복사본을 가리킨다.
  - 채택 도구가 복사본 `accuracy.json`에 `adoption` 항목을 덧쓴다. 그래서 채택판은 `log/b2_map_adopt/20261206_160759/accuracy_adopted.json`에 두었다. 보존본은 채택 전 바이트로 되돌렸다.

## 파일
| 파일 | SHA-256 | 비고 |
|---|---|---|
| `map.yaml` | `b948533207775183ac2fd75191ad39141bef1dd6efb9168e5dffbbc7fd107c01` | nav2 map_server 입력, image `map.pgm`(원 `slam_map.yaml`과 값 같음, 표기만 다시 씀) |
| `map.pgm` | `22d46097a8f61ad99609395bb2b4ddfa66e4230f3e15b6870e81414b23c6acef` | 원 회차 `run/slam_map.pgm`과 바이트 동일 |
| `pose_graph.posegraph` | `a9502144b7868ec042e587b0f2a947657123afc3a0781df36830d49148bb12bc` | Git 제외. 원 회차 `run/`과 `log/b2_map_adopt/20261206_160759/pose_graph/`에 보존(해시 같음). slam_toolbox 이어 작성·재로딩용 |
| `pose_graph.data` | `514f4e151e0e81cd2877f01a03e0284f6f60021d2a573d398c06a228082f50fb` | 〃 |
| `map_info.yaml` | `ff536ee477e34b9b50954a2c710d9648168d53566454f6313bd89a2c5417125b` | revision·월드·모델·센서·마찰·설정·병합 노드 해시, 판정·지표(생성 파일) |
| `applicable_worlds.yaml` | (손 관리 파일, 해시 생략) | 이 지도를 적용할 월드·해시·근거, 미적용 월드와 사유 |

- pose graph 두 파일은 용량 때문에 저장소에 넣지 않는다(2026-11-12 사용자 결정을 따름).
  - `map_info.yaml`의 `pose_graph.files`·`files` 해시는 채택 당시 이 폴더에 둔 파일 기준이며, 위 보존 위치의 파일과 같다.
  - 이어 작성·재로딩이 필요하면 보존 파일을 해시로 확인한 뒤 이 폴더에 둔다.
- **월드별 지도 적용 여부**는 [해시 목록](applicable_worlds.yaml)에 기록한다.

## 좌표계
- map 원점은 robot_2 출발 자세다.
  - world 기준 `T_world_map`은 초기 (−6.800, 0, 0)이다(revision 1·2와 같은 정의·같은 값).
  - 참조 지도와의 최적 정합은 (−6.8006, **−0.0566**, **−0.00134 rad**)다. revision 2의 (−6.807, −0.043, −0.0004)보다 초기값과 차이가 크다.
  - 평가 전용 값이며 운영 위치 추정에 쓰지 않는다.
- `map.yaml` origin (−15.255, −8.056, 0)은 이미지 왼쪽 아래 셀 모서리의 map 좌표다. 해상도 0.05 m, 883×324셀(44.15×16.2 m), trinary, occupied 0.65·free 0.196.
- 셀 수: 자유 234,375 / 점유 6,632 / 미지 45,085. 관측 비율 0.84(지도 사각형 기준).
- revision 2(origin (−15.251, −8.061))와 격자 크기는 같고 원점이 다르다. 셀 단위 비교는 같은 `T_world_map`으로 world 격자에 재표본해서 한다.

## 판정 (개발용 기준)
**`check_map_accuracy.py` 판정(지도 형상, 참조 = 실제 자세로 누적한 앞 LiDAR 격자): PASS**

| 항목 | 기준 | 값(최적 정합) | 참고: 초기 정합 |
|---|---|---|---|
| 장애물 검출 비율 | ≥ 0.95 | 0.996 | 0.868 |
| 역방향 일치 비율 | ≥ 0.80 | 0.873 | 0.734 |
| 벽 오차 p95 | ≤ 0.10 m | 0.050 m | 0.100 m |
| 비교 가능 면적 | ≥ 500 m² | 599.4 m² | 596.3 m² |

**별도 검사(도구가 판정하지 않음): 9개 모두 통과**

| 항목 | 기준 | 값 | 결과 |
|---|---|---|---|
| 주행·저장 | completed, saved_map_usable, 저장 전 정지 확인 | completed, true, 확인 | 통과 |
| 큰 도약(같은 odom 기준 >0.1 m 또는 >0.05 rad) | 0 | 0(전체 도약 2) | 통과 |
| SLAM−실제 위치 최대 | ≤ 0.15 m | 0.134 m(RMS 0.069) | 통과 |
| SLAM−실제 yaw 최대 | ≤ 0.02 rad | 0.0050 rad | 통과 |
| 전체 큰 오표시(>0.30 m) | 0셀 | 0 | 통과 |
| 통로 1~3 오표시(>0.15 m) 합 | ≤ 20셀 | 0 / 0 / 0 | 통과 |
| 동−서 창고 차 \|dx\|, \|dy\| | ≤ 0.05 m | 0.010, 0.036 m | 통과 |
| 관문 간 map−실제 거리 | \|오차\| ≤ 0.10 m | −0.000 / **+0.090** / −0.030 m | 통과(P3–P4 여유 0.01 m) |
| 재로딩 | map_server 셀 불일치 0, deserialize 성공 | 불일치 0, `deserialize_map` 응답, 노드 163 | 통과 |

**추가 검사(월드 변경 확인, 2026-12-06 사용자 승인 항목, 현재 월드 collision 격자 대조): 3개 모두 통과**

| 항목 | 기준 | 값(최적 / 초기 정합) |
|---|---|---|
| 제거한 4번 선반 바닥 범위(1,120셀) 점유 | 0 | 0 / 0 (revision 2는 22) |
| 상자 2개 바닥 범위 점유 | 0 | 0 / 0 |
| 충전 패드(world (18, −6.5) m) 반경 + 0.5 m(0.95 m) 내 점유 | 0 | 0 / 0 (revision 2는 10) |

- 현재 구조에서 0.15 m 넘게 떨어진 점유는 최적 정합 0, 초기 정합 5셀이다. 0.30 m를 넘는 점유는 0이다(revision 2는 82).
- **재로딩:** 채택 전 같은 바이트의 후보 자료로 격리 domain에서 실행했다(`…/eval/reload/reload.json`). 채택 뒤 다시 실행하지는 않았다. 채택 도구의 파일 재로딩 검사(`map_info.yaml` `reload_check`)는 채택 때 통과했다.
- map→odom TF 수신 공백(0.5 s 초과 26회, 최대 2.03 s)은 revision 2와 같은 slam_toolbox 주기 공백이다. 판정 항목이 아니다.

## 사용 범위와 한계
- **초기 정합 차이:** 운영 좌표(B3 영역·AMCL 출발 자세)는 초기 `T_world_map` (−6.8, 0, 0)을 쓴다.
  - 최적 정합과 y −5.7 cm, yaw −1.3 mrad 차이가 있다. 그래서 초기 정합 지표가 revision 2보다 낮다(0.868/0.734).
  - 지도 벽과 world 기준 좌표가 약 5.7 cm 어긋날 수 있다. revision 3 AMCL 회귀와 B3 영역 재검증에서 확인해야 한다.
- **관문 P3–P4 여유:** 거리 오차 +0.090 m로 기준 0.10 m에 여유가 0.01 m뿐이다. 재생성하면 넘을 수 있다.
- **소비자 미갱신(2026-12-06 채택 시점):** 지도만 revision 3이 됐다. 아래 소비자는 아직 revision 2를 쓴다.
  - B3: `src/ax_environment/config/ax_warehouse_regions.json`, `tools/generate_b3_regions.py` `MAP_REVISION`, `corridor_observer` 기본값
  - A3: `team_handoff.launch.py` 기본값
  - D2: `config/dev_live.json`, `d2_live_dev.launch.py` 기본값
  - 실행 노드는 `map_info.yaml`을 읽지 않아 채택만으로 실행이 깨지지는 않는다.
  - 다만 `generate_b3_regions.py`의 revision 방어가 동작해 B3 시험 7개가 실패한다(`B2 채택 지도 revision 변경: B3 영역 근거를 재검증하세요.`).
  - B3가 영역을 3으로 다시 만들면 A3·D2 기본값을 같은 묶음으로 맞춰야 한다. 맞추지 않으면 `FRAME_OR_MAP_MISMATCH`(관측 UNKNOWN)나 `MAP_REVISION_MISMATCH`가 난다.
  - ETA 모델은 학습에 없던 revision을 `MAP_REVISION_UNSEEN`으로 거부한다.
- **낮은 상자 2개:** 지도에서 free지만 물체가 있다. LiDAR 평면 아래라 Nav2 LiDAR 장애물 층에도 보이지 않는다. 지도의 free는 차량 통과 가능을 보장하지 않는다.
- **선반 내부:** 선반판이 앞 LiDAR 평면 밖이라 선반 내부 셀이 대부분 free다. 차체(높이 1.05 m)는 선반판에 닿는다. keepout 등 별도 제약 없이 이 지도만으로 경로를 계획하면 선반 아래로 들어갈 수 있다.
- **2D로 표현할 수 없는 영역:** 선반판 아래와 두 LiDAR 평면 밖의 물체는 지도에서 비어 보여도 차체가 충돌할 수 있다. 별도 collision 제약으로 다룬다.
- **관측 높이 차:** 지도에는 뒤 LiDAR(0.289 m)가 본 낮은 구조가 들어 있다. AMCL은 앞 0.409 m 스캔만 쓴다. 그 영향은 확인하지 않았다.
- **배치 물체:** 지도는 작성 시점의 상자 배치를 기준으로 한다.
  - 상자를 추가·이동하면 실시간 장애물 층(관측 가능한 높이일 때만)이 반영해야 하며, 지도는 바꾸지 않는다.
  - 시설(벽·기둥·선반) 변경은 지도 갱신 대상이다.
- **렌더 조건:** 작성 회차는 Mesa 우회 설정 없이(d3d12, revision 2와 같은 조건) 돌렸다. 우회 설정(`MESA_EXTENSION_OVERRIDE`)에서의 지도 동등성은 확인하지 않았다.
- **시뮬레이션 조건:** 바퀴 odom이 매우 정확하다(odom 단독 위치 최대 0.100 m). 실물 odom 오차나 마찰 변경 조건에서의 지도 품질은 알 수 없다.
- **회차 간 편차:** 같은 설정이라도 회차마다 SLAM 결과가 다를 수 있다(revision 1 때 d105 0.222 m). 재생성해도 같은 품질을 보장하지 않는다.
- **메타정보 경로:** 작성 회차를 별도 사본 작업공간(12e1574 `git clone --shared`, `/tmp/ax_w7/b2map/wt`)에서 실행했다.
  - 그래서 `map_info.yaml`의 설정·병합 노드·경로 `source`·`file`이 그 사본의 절대 경로로 기록돼 있다.
  - 대조에는 해시를 쓴다. `code.git_commit`은 12e1574, `git_dirty`는 false다.

## 이력
- **revision 2(2026-11-15 채택, 2026-12-06 교체):**
  - c365b03의 질감 월드 `6c78d56c…`(4번 선반 있음)에서 만든 지도다.
  - 도구 PASS. 별도 검사 중 큰 도약 1건(0.1072 m)이 기준을 넘었고, 사용자가 이를 알고 채택했다.
  - 4번 선반을 제거한 월드와 대조하면 다음 결과가 나와 현재 월드에 부적합했다(`/tmp/ax_w7/B2_STEP1.md`, `log/b2_map_current/20261206_160142_rev3_candidate/step1/`).
    - 선반 바닥 범위 점유 22셀
    - 현재 구조에서 0.30 m 넘는 점유 82셀
    - 충전 패드 반경 0.95 m 내 점유 10셀
  - 백업: `log/b2_map_adopt/20261206_160759/backup_rev2_maps/`(지도·메타·적용 목록·README·기준 파일, 해시 대조). pose graph는 `log/b2_map_adopt/20261115_094242/pose_graph_moved/`.
  - revision 2의 AMCL 회귀(2026-11-15, robot_2 단독 중앙 경로 1회, 판정 항목 PASS·회차 not_judged)는 그 지도의 결과이며 revision 3에 적용하지 않는다.
- **revision 1(2026-11-12 채택, 2026-11-15 교체):**
  - 단색 보존 월드 `9b5bb281…`(상자 143개)에서 만든 지도다. 상자 141개 제거 뒤 최신 월드에 부적합했다(삭제 상자 잔상 783셀).
  - 백업: `log/b2_map_adopt/20261115_094242/backup_rev1_maps/`. 채택 보고 `log/b2_map_adopt/20261112_111033/REPORT.md`.
- **2026-11-11 후보(채택 안 함):** `log/b2_mapping/20261111_143110/`. 앞 `scan_filtered`만 썼고, 동−서 창고 (+0.17, −0.27) m 어긋남, 통로 1 가짜 점유 88셀이 있었다.

## 재생성·채택
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
# 주행·저장(격리 domain). 세션 기본 SLAM 입력은 앞·뒤 병합(--scan merged)
bash src/ax_localization/scripts/run_mapping_session.sh --world planned/ax_warehouse.world \
  --route src/ax_localization/config/routes/ax_warehouse_full.yaml --gate-dir <관문 폴더> --domain <N> [--wait-before-drive]
# 평가: 복사본에서 판정만(--adopt 없이) → judgment PASS 확인
rsync -a --exclude accuracy.json <회차>/run <회차>/session <평가 폴더>/
python3 src/ax_localization/scripts/check_map_accuracy.py <평가 폴더>/run \
  --criteria src/ax_localization/maps/ax_warehouse/acceptance_criteria_dev.yaml
# 별도 검사(도약·통로 오표시·동서 차·관문·재로딩)를 기준 파일의 supplementary 항목대로 확인한 뒤 채택
python3 src/ax_localization/scripts/check_map_accuracy.py <평가 폴더>/run \
  --criteria src/ax_localization/maps/ax_warehouse/acceptance_criteria_dev.yaml \
  --adopt --map-dir src/ax_localization/maps/ax_warehouse
```
- revision 3 회차는 revision 2 하네스 사본(`log/b2_map_current/20261206_160142_rev3_candidate/harness/`)으로 실행했다. 사본에서 작업공간 경로를 `AX_WS`로 바꿨다.
- **세션을 백그라운드로 실행할 때:** 비대화형 셸의 백그라운드 작업은 SIGINT 무시 상태를 물려받는다. 세션 스크립트의 `trap`으로는 이를 되살리지 못한다.
  - `env --default-signal=INT,QUIT`로 시작하거나 SIGTERM으로 정지한다(revision 3 1회차에서 확인).
- `--adopt`는 pose graph 두 파일도 이 폴더에 복사한다. 원 회차와 해시를 대조한 뒤 이 폴더에서 빼 둔다(Git 제외).
- `--adopt`는 입력 폴더의 `accuracy.json`에 `adoption` 항목을 덧쓴다. 보존 자료를 입력으로 쓰면 채택 전에 따로 복사해 둔다.
- `--adopt`는 judgment가 PASS일 때만 채택한다. 별도 검사 항목은 도구가 판정하지 않으므로 채택 전에 따로 확인한다. 불통과가 있으면 채택 여부를 사용자가 정한다.

## 남은 일
- revision 3 AMCL 회귀(robot_2 중앙 경로 반복, 4대 동시 1회). 초기 정합 차이(y −5.7 cm)의 영향을 확인한다.
- 단색 월드 LiDAR 동등성 실측(적용 목록 이동 여부).
- 소비자 revision 정합: B3 영역 재생성, A3·D2 기본값(각 담당, 같은 묶음).
- revision 3 1회차 odom 만료 0.30 s 사건(원시 odom stamp는 연속, mapping_drive 수신·처리 지연 추정)의 원인 확인.
- slam_toolbox map→odom TF 주기 공백의 원인 확인.
- 별도 검사 항목(도약 등)을 `check_map_accuracy.py` 판정에 넣을지 결정.
