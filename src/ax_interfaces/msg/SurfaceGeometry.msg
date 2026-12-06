# C2 관측 윗면의 기하 1개(SurfaceObservation 항목). 기준 frame은 frame_id다.
string frame_id                 # 기준 frame. 처음 관측은 카메라 optical, 변환본은 C2 target_frame
geometry_msgs/Point center      # 윗면 중심(m)
geometry_msgs/Vector3 normal    # 단위 법선. SurfaceObservation.normal_convention(camera_facing: 카메라 쪽)을 따른다. 물체 바깥 방향 보장 아님
geometry_msgs/Vector3 tangent   # 평면 안 긴 변 방향(width_m 방향)
geometry_msgs/Vector3 across    # 평면 안 짧은 변 방향(depth_m 방향)
float64 width_m                 # 긴 변 관측 크기(m)
float64 depth_m                 # 짧은 변 관측 크기(m)
