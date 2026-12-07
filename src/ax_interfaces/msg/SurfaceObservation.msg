# C2 → C3·C4. C1 검출 1개에 대한 윗면 관측 사실(EVENT). 거절 관측도 사유와 함께 보낸다.
# meta.valid=true는 평면 적합(validity_scope=plane_fit) 유효일 뿐이다. 등록 물체 동일성·바깥 법선·흡착 적합·집기 성공이 아니다.
# object_id·질량·scene_revision·흡착 적합·관측–물체 대응 판정은 넣지 않는다(C3·C4가 어댑터 입력으로 붙인다).
uint32 SCHEMA_VERSION=1
uint8 TRANSFORM_DISABLED=0      # C2 target_frame 설정 없음
uint8 TRANSFORM_NOT_ATTEMPTED=1 # 관측이 VALID가 아니라 변환하지 않음
uint8 TRANSFORM_OK=2            # 관측 stamp_ns의 TF로 변환함. transformed 1개
uint8 TRANSFORM_FAILED=3        # TF 없음·stamp 불일치·대기 초과·종료 등. transform_reason
uint8 TRANSFORM_REJECTED=4      # 변환 결과 거부(비강체 등). transform_reason
StateMeta meta                  # header.stamp=관측 원본 stamp(카메라 영상 header 그대로), header.frame_id=처음 관측 카메라 optical frame
                                # source_id=C2 노드 이름, source_session_id=프로세스 시작마다 발급, revision=발행마다 1 증가(사건 순번)
                                # valid=(status==VALID), validity_reason=reasons[0](valid면 빈 문자열)
int64 stamp_ns                  # 권위 시각(정수 ns). meta.header.stamp와 정확히 같아야 한다
string robot_id                 # robot_<n>
string camera                   # 카메라 이름(같은 로봇의 여러 카메라를 이 필드로 구분)
string source                   # 입력 처리 단계(robot_<n>/sensors/<camera>/processed)
string observation_id           # obs-…(관측 1회 ID, 지속 object_id 아님). 관측이 없는 거절이면 빈 문자열
string validity_scope           # plane_fit
string normal_convention        # camera_facing
string roi_origin               # ROI 출처(c1_detection). 관측이 없으면 빈 문자열
string status                   # VALID / REJECTED(C2 평면 적합 상태). 관측이 없으면 REJECTED
string[] reasons                # 거절 사유 코드 전부(검출 연결·평면 적합 단계)
# C1 검출 연결
uint32 detection_index          # 검출 배열 안 순번
string detection_id             # vision_msgs Detection2D.id(없으면 빈 문자열)
string class_id                 # 최고 점수 가설 class_id(가설 없으면 빈 문자열)
float64 score                   # 그 가설 점수(가설 없으면 NaN)
float64 bbox_center_u           # 검출 bbox 중심 u(px)
float64 bbox_center_v           # 검출 bbox 중심 v(px)
float64 bbox_size_u             # 검출 bbox 폭(px)
float64 bbox_size_v             # 검출 bbox 높이(px)
uint32 detections_in_array      # 같은 검출 배열의 검출 수
# 기하(status=VALID일 때만 1개)
SurfaceGeometry[<=1] observed   # 처음 관측 카메라 optical frame 기하
bool axis_ambiguous             # 긴 변/짧은 변 비가 90° 축 모호 기준 이하. VALID일 때만 의미
# 평면 품질(관측 기하 설명값. 성공 확률 아님). 계산하지 못한 값은 실수 NaN, 개수 -1
int32 roi_pixel_count
int32 valid_point_count
float64 valid_fraction
bool edge_clipped
int32[] roi_used                # [u_min, v_min, u_max, v_max](영상 경계로 자른 ROI) 또는 빈 배열
float64 inlier_fraction
float64 second_plane_fraction
float64 component_fraction
float64 plane_rms_m             # 평면 잔차 RMS(m)
float64 plane_p95_m             # 평면 잔차 절댓값 95 백분위(m)
int32 surface_point_count
float64 incidence_deg           # 시선과 법선 사이 각(도)
# 선택 TF 변환(C2 target_frame 설정 시)
uint8 transform_status          # 위 TRANSFORM_ 상수
string transform_reason         # FAILED·REJECTED 사유(그 외 빈 문자열)
int64 transform_stamp_ns        # 변환이 나타내는 시각. OK면 stamp_ns와 같고 그 외 0
SurfaceGeometry[<=1] transformed # OK일 때만 1개. 계보: observed[0].frame_id → transformed[0].frame_id @ stamp_ns
