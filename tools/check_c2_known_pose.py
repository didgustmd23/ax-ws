#!/usr/bin/env python3
"""C2 표면 추정을 Gazebo의 알려진 상자 자세와 비교하는 개발 시험 도구.

범위
  - 실행 중인 격리 ax_test 월드에 갈색 20 cm 상자 사본(월드 sample_fit_medium_01과 같은 크기·재질·질량)을
    자기 이름으로 생성·삭제한다. 월드의 원래 상자·로봇은 움직이지 않고 주행·팔 명령을 보내지 않는다.
  - Gazebo 물체·로봇 자세는 시험 기준값으로만 쓴다. C2·C3·C4 입력으로 넘기지 않는다.
  - gt_projection 모드: 상자 꼭짓점을 카메라에 투영해 만든 bbox를 C1과 같은 vision_msgs/Detection2DArray 형식으로
    발행한다. 이것은 **정답 투영 입력이며 인식 결과가 아니다. C1 검출 오차는 포함하지 않는다.**
  - observe 모드: 검출을 발행하지 않고 카메라 stamp마다 기준값만 기록한다(실제 C1을 따로 실행할 때 사용).
  - 판정 기준이 승인되지 않았으므로 결과는 not_judged다. 오차 수치만 기록한다.

순수 계산 함수(투영·기준값·대조·요약)는 ROS 없이 tools/tests/test_c2_known_pose.py가 검사한다.
"""

import argparse
import hashlib
import json
import math
import subprocess
import sys
import time
import uuid
from collections import Counter
from pathlib import Path

import numpy as np

NS = 1_000_000_000
BOX_MODEL = 'sample_fit_medium_01'
BOX_SIZE_M = (0.2, 0.2, 0.2)
BOX_MASS_KG = 0.36
BOX_INERTIA = 0.0024
# 월드 sample_fit_medium_01(12e1574)과 같은 색. 질감 이미지는 없다
BOX_AMBIENT = '0.55 0.32 0.12 1'
BOX_DIFFUSE = '0.75 0.50 0.23 1'
INPUT_LABEL = 'gt_projection: 정답 투영 입력, 인식 결과 아님, C1 오차 제외'
PROPOSED_LIMITS = {'center_error_m': 0.020, 'normal_error_deg': 5.0, 'status': 'proposal_only_not_approved'}

# 전방 카메라 조건: 카메라 원점에서 상자 앞면까지 로봇 +X 거리, 로봇 +Y 편심, 상자 yaw(로봇 기준)
FRONT_CONDITIONS = {
    'F1': {'distance_m': 0.8, 'lateral_m': 0.0, 'yaw_deg': 0.0},
    'F2': {'distance_m': 1.2, 'lateral_m': 0.0, 'yaw_deg': 0.0},
    'F3': {'distance_m': 2.0, 'lateral_m': 0.0, 'yaw_deg': 0.0},
    'F4': {'distance_m': 1.2, 'lateral_m': 0.0, 'yaw_deg': 20.0},
    'F5': {'distance_m': 1.2, 'lateral_m': 0.0, 'yaw_deg': 40.0},
    'F6': {'distance_m': 1.2, 'lateral_m': 0.3, 'yaw_deg': 0.0},
}

# 팔 카메라 조건: 상자 윗면 중심이 지날 영상 픽셀(u, v)과 상자 yaw(로봇 기준).
# 고정 자세 치구에서 흡착 헤드가 가리지 않는 아래쪽 행(바닥이 보이는 영역)을 고른다
ARM_CONDITIONS = {
    'A1': {'pixel': (320, 420), 'yaw_deg': 0.0},
    'A2': {'pixel': (200, 420), 'yaw_deg': 0.0},
    'A3': {'pixel': (440, 420), 'yaw_deg': 0.0},
    'A4': {'pixel': (320, 420), 'yaw_deg': 30.0},
}
CONDITIONS = {'front_rgbd': FRONT_CONDITIONS, 'arm_rgbd': ARM_CONDITIONS}

# 상자 면: 이름, 상자 좌표계 바깥 법선 축(0=x,1=y,2=z), 부호
FACES = (('+x', 0, 1.0), ('-x', 0, -1.0), ('+y', 1, 1.0), ('-y', 1, -1.0), ('+z', 2, 1.0), ('-z', 2, -1.0))


# 사원수(x, y, z, w) → 3×3 회전 행렬
def quat_matrix(quat):
    x, y, z, w = (float(value) for value in quat)
    norm = math.sqrt(x * x + y * y + z * z + w * w)

    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('quaternion is not finite or zero')

    x, y, z, w = x / norm, y / norm, z / norm, w / norm

    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


# 위치·사원수 → 4×4 동차 변환
def pose_matrix(position, quat):
    matrix = np.eye(4)
    matrix[:3, :3] = quat_matrix(quat)
    matrix[:3, 3] = np.asarray(position, dtype=float)

    return matrix


# z축 yaw(rad) → 사원수(x, y, z, w)
def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


# 4×4 강체 변환의 역변환
def invert(matrix):
    rotation, translation = matrix[:3, :3], matrix[:3, 3]
    result = np.eye(4)
    result[:3, :3] = rotation.T
    result[:3, 3] = -rotation.T @ translation

    return result


# 점 배열(N×3)에 변환 적용
def apply(matrix, points):
    points = np.atleast_2d(np.asarray(points, dtype=float))

    return points @ matrix[:3, :3].T + matrix[:3, 3]


# 상자 8개 꼭짓점(상자 좌표계)
def box_corners(size):
    half = np.asarray(size, dtype=float) / 2
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], dtype=float)

    return signs * half


# 상자 6면의 중심·바깥 법선·면 크기(긴 변, 짧은 변)를 대상 좌표계로 구한다
def box_faces(box_in_frame, size):
    size = np.asarray(size, dtype=float)
    rotation = box_in_frame[:3, :3]
    faces = []

    for name, axis, sign in FACES:
        local_center = np.zeros(3)
        local_center[axis] = sign * size[axis] / 2
        local_normal = np.zeros(3)
        local_normal[axis] = sign
        others = sorted((float(size[index]) for index in range(3) if index != axis), reverse=True)

        faces.append({'face': name,
                      'center': apply(box_in_frame, local_center)[0],
                      'normal': rotation @ local_normal,
                      'dims_m': others})

    return faces


# 카메라 좌표계(광학: +Z 전방) 기준으로 카메라를 향한 면만 고르고 시선 입사각(도)을 붙인다
def visible_faces(faces_in_camera):
    result = []

    for face in faces_in_camera:
        to_camera = -face['center']
        distance = float(np.linalg.norm(to_camera))
        facing = float(face['normal'] @ to_camera) / distance if distance > 0 else -1.0

        if facing > 1e-6:
            incidence = math.degrees(math.acos(min(1.0, facing)))
            result.append(dict(face, incidence_deg=incidence))

    return sorted(result, key=lambda item: item['incidence_deg'])


# 카메라 좌표계 점들을 핀홀 K로 투영해 영상 안 bbox(중심·크기, 픽셀)를 만든다.
# 꼭짓점이 near 앞에 하나라도 있으면 None. 영상 밖은 잘라 내고 clipped 표시
def project_bbox(points_in_camera, k, width, height, near_m=0.05):
    points = np.atleast_2d(np.asarray(points_in_camera, dtype=float))

    if np.any(points[:, 2] <= near_m):
        return None

    fx, cx, fy, cy = float(k[0]), float(k[2]), float(k[4]), float(k[5])
    u = fx * points[:, 0] / points[:, 2] + cx
    v = fy * points[:, 1] / points[:, 2] + cy

    u_min, u_max = max(0.0, float(u.min())), min(float(width), float(u.max()))
    v_min, v_max = max(0.0, float(v.min())), min(float(height), float(v.max()))

    if u_max - u_min < 1.0 or v_max - v_min < 1.0:
        return None

    clipped = bool(u.min() < 0 or v.min() < 0 or u.max() > width or v.max() > height)

    return {'center_x': (u_min + u_max) / 2, 'center_y': (v_min + v_max) / 2,
            'size_x': u_max - u_min, 'size_y': v_max - v_min, 'clipped': clipped}


# 조건 이름·반복 번호에 대해 상자 세계 자세(x, y, z, yaw)를 만든다.
# 앞면 중심이 카메라 원점에서 로봇 +X로 distance만큼 떨어지게 두고 jitter(±m)를 x·y에 더한다
def placement(robot_in_world, camera_in_base, condition, jitter_xy, size=BOX_SIZE_M):
    robot_rotation = robot_in_world[:3, :3]
    robot_yaw = math.atan2(robot_rotation[1, 0], robot_rotation[0, 0])
    camera_origin = apply(robot_in_world, camera_in_base)[0]

    forward = np.array([math.cos(robot_yaw), math.sin(robot_yaw), 0.0])
    left = np.array([-math.sin(robot_yaw), math.cos(robot_yaw), 0.0])

    face_center = camera_origin + forward * condition['distance_m'] + left * condition['lateral_m']
    center = face_center + forward * size[0] / 2
    center = center + forward * jitter_xy[0] + left * jitter_xy[1]

    return {'x': float(center[0]), 'y': float(center[1]), 'z': float(size[2] / 2 + 0.002),
            'yaw': float(robot_yaw + math.radians(condition['yaw_deg']))}


# 카메라 픽셀(u, v) 광선이 상자 윗면 높이 평면과 만나는 점에 윗면 중심을 두는 상자 세계 자세.
# 광선이 위를 향하거나 평면이 카메라 뒤면 ValueError
def placement_pixel(camera_in_world, k, condition, jitter_xy, robot_yaw, size=BOX_SIZE_M):
    u, v = condition['pixel']
    ray = np.array([(u - float(k[2])) / float(k[0]), (v - float(k[5])) / float(k[4]), 1.0])
    direction = camera_in_world[:3, :3] @ ray
    origin = camera_in_world[:3, 3]
    top = size[2] + 0.002

    if direction[2] >= -1e-9 or origin[2] <= top:
        raise ValueError('pixel ray does not reach the box-top plane')

    scale = (top - origin[2]) / direction[2]
    hit = origin + scale * direction

    return {'x': float(hit[0] + jitter_xy[0]), 'y': float(hit[1] + jitter_xy[1]), 'z': float(size[2] / 2 + 0.002),
            'yaw': float(robot_yaw + math.radians(condition['yaw_deg']))}


# 조건별 반복 jitter(시드 고정, 각 성분 ±limit_m 균등)
def jitters(repeats, limit_m, seed):
    rng = np.random.default_rng(seed)

    return [tuple(float(value) for value in rng.uniform(-limit_m, limit_m, size=2)) for _ in range(repeats)]


# 두 방향 사이 각(도). 부호 무시 여부 선택
def angle_deg(first, second, unsigned=False):
    first = np.asarray(first, dtype=float)
    second = np.asarray(second, dtype=float)
    cosine = float(first @ second / (np.linalg.norm(first) * np.linalg.norm(second)))

    if unsigned:
        cosine = abs(cosine)

    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


# C2 추정 중심·법선을 보이는 기준 면과 대조한다.
# 대응 면 = 추정 법선과 각이 가장 작은 보이는 면. 가장 정면인 면(expected)과 다르면 face_match=False
def compare_surface(center, normal, width_m, depth_m, faces):
    if not faces:
        return {'status': 'NO_VISIBLE_FACE'}

    center = np.asarray(center, dtype=float)
    normal = np.asarray(normal, dtype=float)
    # 저장된 JSON에서 다시 읽은 면은 목록이므로 배열로 바꾼다
    faces = [dict(face, center=np.asarray(face['center'], dtype=float), normal=np.asarray(face['normal'], dtype=float))
             for face in faces]
    matched = min(faces, key=lambda face: angle_deg(normal, face['normal']))
    offset = center - matched['center']
    along = float(offset @ matched['normal'])
    in_plane = offset - along * matched['normal']
    observed = sorted((float(width_m), float(depth_m)), reverse=True)

    return {'status': 'COMPARED', 'face': matched['face'], 'expected_face': faces[0]['face'],
            'face_match': matched['face'] == faces[0]['face'],
            'reference_incidence_deg': matched['incidence_deg'],
            'center_error_m': float(np.linalg.norm(offset)),
            'center_error_normal_m': along,
            'center_error_in_plane_m': float(np.linalg.norm(in_plane)),
            'center_error_xyz_m': [float(value) for value in offset],
            'normal_error_deg': angle_deg(normal, matched['normal']),
            'size_error_m': [observed[index] - matched['dims_m'][index] for index in range(2)]}


# 기준 상자·로봇 자세와 카메라 TF로 카메라·base 좌표계의 보이는 면을 만든다
def reference(box_in_world, robot_in_world, camera_in_base, size=BOX_SIZE_M):
    camera_in_world = robot_in_world @ camera_in_base
    box_in_camera = invert(camera_in_world) @ box_in_world
    box_in_base = invert(robot_in_world) @ box_in_world
    camera_faces = visible_faces(box_faces(box_in_camera, size))
    names = [face['face'] for face in camera_faces]
    base_faces = [face for face in box_faces(box_in_base, size) if face['face'] in names]
    incidence = {face['face']: face['incidence_deg'] for face in camera_faces}
    base_faces = sorted((dict(face, incidence_deg=incidence[face['face']]) for face in base_faces),
                        key=lambda item: item['incidence_deg'])

    return {'box_in_camera': box_in_camera, 'camera_faces': camera_faces, 'base_faces': base_faces}


# 분위수 요약(빈 목록이면 None)
def stats(values):
    values = [float(value) for value in values if value is not None and math.isfinite(value)]

    if not values:
        return None

    array = np.asarray(values)

    return {'n': len(values), 'mean': float(array.mean()), 'median': float(np.median(array)),
            'p95': float(np.percentile(array, 95)), 'max': float(array.max())}


# C2 기록 행(JSON Lines)을 stamp_ns별로 묶는다
def index_record(rows):
    results, rejected = {}, {}

    for row in rows:
        if row.get('event') == 'detection_result':
            results.setdefault(row['stamp_ns'], []).append(row)
        elif row.get('event') == 'detection_array_rejected' and row.get('stamp_ns') is not None:
            rejected.setdefault(row['stamp_ns'], []).append(row)

    return results, rejected


# 사유 문자열의 코드 부분(첫 ':' 앞)
def reason_code(text):
    return str(text).split(':', 1)[0]


# 발행 표본 하나를 C2 기록과 대조한 결과 행
def evaluate_sample(sample, results, rejected):
    row = {'condition': sample['condition'], 'repeat': sample['repeat'], 'stamp_ns': sample['stamp_ns']}
    found = results.get(sample['stamp_ns'], [])

    if not found:
        reasons = [reason_code(text) for item in rejected.get(sample['stamp_ns'], []) for text in item['reasons']]
        row['outcome'] = 'ARRAY_REJECTED' if reasons else 'NO_RECORD'
        row['reasons'] = reasons

        return row

    result = found[0]
    plane = result.get('plane_fit') or {}
    row['link_status'] = result.get('link_status')
    row['plane_status'] = plane.get('status')
    # 연결 사유와 평면 사유가 같은 코드를 반복하므로 순서를 유지해 한 번만 센다
    codes = [reason_code(text) for text in list(result.get('reasons', [])) + list(plane.get('reasons', []))]
    row['reasons'] = list(dict.fromkeys(codes))
    row['latency_sim_s'] = (result['ros_now_ns'] - sample['stamp_ns']) / NS
    row['wait_wall_s'] = result.get('wait_wall_s')
    row['array_compute_s'] = result.get('array_compute_s')
    row['quality'] = plane.get('quality')

    if plane.get('status') != 'VALID':
        row['outcome'] = 'PLANE_' + str(plane.get('status'))

        return row

    row['outcome'] = 'VALID'
    row['camera'] = compare_surface(plane['center'], plane['normal'], plane['width_m'], plane['depth_m'],
                                    sample['camera_faces'])
    transform = result.get('transform') or {}
    row['transform_status'] = transform.get('status')

    if transform.get('status') == 'OK':
        moved = transform['observation']
        row['base'] = compare_surface(moved['center'], moved['normal'], moved['width_m'], moved['depth_m'],
                                      sample['base_faces'])

    return row


# 조건별 유효율·오차·지연 요약
def summarize(rows):
    summary = {}

    for name in sorted({row['condition'] for row in rows}):
        items = [row for row in rows if row['condition'] == name]
        outcomes, reasons = {}, {}

        for row in items:
            outcomes[row['outcome']] = outcomes.get(row['outcome'], 0) + 1

            for code in row.get('reasons', []):
                reasons[code] = reasons.get(code, 0) + 1

        valid = [row for row in items if row['outcome'] == 'VALID']
        compared = [row['camera'] for row in valid if row['camera'].get('status') == 'COMPARED']
        based = [row['base'] for row in valid if row.get('base', {}).get('status') == 'COMPARED']

        summary[name] = {
            'published': len(items),
            'c2_results': sum(1 for row in items if row.get('link_status') is not None),
            'link_status': dict(Counter(row['link_status'] for row in items if row.get('link_status') is not None)),
            'valid': len(valid),
            'valid_rate': len(valid) / len(items) if items else None,
            'outcomes': outcomes, 'reasons': reasons,
            'face_match': sum(1 for item in compared if item['face_match']),
            'camera_center_error_m': stats(item['center_error_m'] for item in compared),
            'camera_center_error_normal_abs_m': stats(abs(item['center_error_normal_m']) for item in compared),
            'camera_center_error_in_plane_m': stats(item['center_error_in_plane_m'] for item in compared),
            'camera_normal_error_deg': stats(item['normal_error_deg'] for item in compared),
            'size_error_long_abs_m': stats(abs(item['size_error_m'][0]) for item in compared),
            'size_error_short_abs_m': stats(abs(item['size_error_m'][1]) for item in compared),
            'base_center_error_m': stats(item['center_error_m'] for item in based),
            'base_normal_error_deg': stats(item['normal_error_deg'] for item in based),
            'latency_sim_s': stats(row.get('latency_sim_s') for row in items),
            'wait_wall_s': stats(row.get('wait_wall_s') for row in items),
            'array_compute_s': stats(row.get('array_compute_s') for row in items),
        }

    return summary


# 비유한 실수·numpy 값을 JSON에 쓸 수 있게 정리한다
def clean(value):
    if isinstance(value, dict):
        return {str(key): clean(item) for key, item in value.items()}

    if isinstance(value, (list, tuple)):
        return [clean(item) for item in value]

    if isinstance(value, np.ndarray):
        return clean(value.tolist())

    if isinstance(value, (np.floating, float)):
        return float(value) if math.isfinite(value) else None

    if isinstance(value, np.integer):
        return int(value)

    return value


# 갈색 상자 사본 SDF(월드 sample_fit_medium_01과 같은 크기·질량·관성·색)
def box_sdf(name):
    size = ' '.join(str(value) for value in BOX_SIZE_M)

    return f"""<sdf version="1.9"><model name="{name}"><static>false</static><link name="body">
      <inertial><mass>{BOX_MASS_KG}</mass><inertia><ixx>{BOX_INERTIA}</ixx><iyy>{BOX_INERTIA}</iyy>
      <izz>{BOX_INERTIA}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>{size}</size></box></geometry>
      <material><ambient>{BOX_AMBIENT}</ambient><diffuse>{BOX_DIFFUSE}</diffuse></material></visual>
      </link></model></sdf>"""


# gz 서비스 요청(성공 응답이 아니면 예외)
def gz_request(world, action, reqtype, request):
    result = subprocess.run(['gz', 'service', '-s', f'/world/{world}/{action}', '--reqtype', reqtype,
                             '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', request],
                            capture_output=True, text=True, timeout=10)

    if result.returncode or 'data: true' not in result.stdout:
        raise RuntimeError(f'gz {action} failed: {result.stderr or result.stdout}')


# 파일 sha256
def file_sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# 저장소 HEAD(없으면 None)
def git_head():
    result = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=Path(__file__).resolve().parents[1],
                            capture_output=True, text=True)

    return result.stdout.strip() or None


# JSON Lines 읽기(마지막 미완성 줄은 무시)
def read_jsonl(path):
    rows = []

    for line in Path(path).read_text(encoding='utf-8').splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue

    return rows


# Gazebo·ROS를 사용해 조건별 표본을 발행·기록하고 C2 기록과 대조한다
def run(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as SENSOR
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo
    from tf2_ros import Buffer, TransformListener
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
    from gz.transport13 import Node as GazeboNode
    from gz.msgs10.pose_v_pb2 import Pose_V

    robot, camera = args.robot_id, args.camera
    optical = f'{robot}/{camera}_optical_frame'
    rclpy.init()
    node = rclpy.create_node('c2_known_pose_check', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    tf = Buffer(node=node)
    TransformListener(tf, node)
    publisher = node.create_publisher(Detection2DArray, f'/ax/{robot}/{args.detection_topic}', SENSOR)
    latest = {}
    poses = {}

    # 카메라 정보 수신(stamp·K). 영상 대신 같은 stamp의 CameraInfo만 받아 대역폭을 줄인다
    def on_info(message):
        latest['info'] = message
        latest['info_wall'] = time.monotonic()

    node.create_subscription(CameraInfo, f'/ax/{robot}/sensors/{camera}/processed/camera_info', on_info, SENSOR)
    transport = GazeboNode()

    # Gazebo 동적 자세 수신(로봇·시험 상자)
    def on_pose(message):
        for item in message.pose:
            poses[item.name] = (item.position.x, item.position.y, item.position.z,
                                item.orientation.x, item.orientation.y, item.orientation.z, item.orientation.w)

    # 고정(static) 치구 로봇은 dynamic_pose에 없으므로 pose/info도 함께 받는다
    for topic in ('dynamic_pose/info', 'pose/info'):
        if not transport.subscribe(Pose_V, f'/world/{args.world}/{topic}', on_pose):
            raise RuntimeError('cannot subscribe Gazebo poses; check GZ_PARTITION')

    # 조건이 될 때까지 ROS를 돌린다(벽시계 상한)
    def wait_for(predicate, timeout, what):
        end = time.monotonic() + timeout

        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

            if predicate():
                return

        raise RuntimeError('timed out waiting for ' + what)

    # 현재 CameraInfo stamp(정수 ns)
    def info_ns():
        stamp = latest['info'].header.stamp

        return stamp.sec * NS + stamp.nanosec

    # 자세 튜플 → 4×4
    def matrix_of(name):
        value = poses[name]

        return pose_matrix(value[:3], value[3:])

    samples, placements_log, active = [], [], None
    output = {'mode': args.mode, 'input_label': INPUT_LABEL if args.mode == 'gt_projection' else
              'observe: 검출 미발행, 기준값만 기록(외부 C1 검출 사용)',
              'judgement': 'not_judged', 'proposed_limits': PROPOSED_LIMITS,
              'head': git_head(), 'robot_id': robot, 'camera': camera, 'world': args.world,
              'detection_topic': f'/ax/{robot}/{args.detection_topic}', 'c2_record': str(args.c2_record),
              'c2_params': str(args.c2_params) if args.c2_params else None,
              'c2_params_sha256': file_sha256(args.c2_params) if args.c2_params else None,
              'box': {'size_m': BOX_SIZE_M, 'mass_kg': BOX_MASS_KG, 'source_model': BOX_MODEL},
              'repeats': args.repeats, 'samples_per_repeat': args.samples, 'jitter_m': args.jitter,
              'seed': args.seed, 'rate_hz': args.rate_hz, 'settle_sim_s': args.settle}
    run_start = None

    try:
        wait_for(lambda: robot in poses and 'info' in latest, 60, 'robot pose and camera info')
        wait_for(lambda: tf.can_transform(f'{robot}/base_link', optical, Time()), 30, 'camera TF')
        transform = tf.lookup_transform(f'{robot}/base_link', optical, Time()).transform
        camera_in_base = pose_matrix(
            (transform.translation.x, transform.translation.y, transform.translation.z),
            (transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w))
        output['camera_in_base'] = camera_in_base
        run_start = (time.monotonic(), info_ns())
        names = [name.strip() for name in args.conditions.split(',') if name.strip()]

        for index, name in enumerate(names):
            condition = CONDITIONS[camera][name]

            for repeat, jitter in enumerate(jitters(args.repeats, args.jitter, args.seed + index)):
                robot_before = matrix_of(robot)
                if camera == 'arm_rgbd':
                    robot_yaw = math.atan2(robot_before[1, 0], robot_before[0, 0])
                    spot = placement_pixel(robot_before @ camera_in_base, latest['info'].k, condition, jitter,
                                           robot_yaw)
                else:
                    spot = placement(robot_before, camera_in_base[:3, 3], condition, jitter)
                active = 'c2_known_box_' + uuid.uuid4().hex[:8]
                quat = yaw_quat(spot['yaw'])
                gz_request(args.world, 'create', 'gz.msgs.EntityFactory',
                           f'sdf: {json.dumps(box_sdf(active))} pose: {{position: {{x: {spot["x"]} y: {spot["y"]} '
                           f'z: {spot["z"]}}} orientation: {{z: {quat[2]} w: {quat[3]}}}}}')
                wait_for(lambda: active in poses, 20, 'test box pose')
                settle_after = info_ns() + int(args.settle * NS)
                wait_for(lambda: info_ns() >= settle_after, 60, 'settle time')
                box_start = matrix_of(active)
                last_sent, sent, seen = None, 0, set()

                while sent < args.samples:
                    wait_for(lambda: info_ns() not in seen, 20, 'new camera stamp')
                    stamp_ns = info_ns()
                    seen.add(stamp_ns)

                    if last_sent is not None and stamp_ns - last_sent < NS / args.rate_hz:
                        continue

                    info = latest['info']
                    box_in_world = matrix_of(active)
                    robot_in_world = matrix_of(robot)
                    ref = reference(box_in_world, robot_in_world, camera_in_base)
                    corners = apply(ref['box_in_camera'], box_corners(BOX_SIZE_M))
                    bbox = project_bbox(corners, info.k, info.width, info.height)
                    sample = {'condition': name, 'repeat': repeat, 'stamp_ns': stamp_ns, 'bbox': bbox,
                              'box_world': box_in_world, 'robot_world': robot_in_world,
                              'camera_faces': ref['camera_faces'], 'base_faces': ref['base_faces']}

                    if args.mode == 'gt_projection' and bbox is not None:
                        array = Detection2DArray()
                        array.header = info.header
                        item = Detection2D()
                        item.header = info.header
                        item.bbox.center.position.x, item.bbox.center.position.y = bbox['center_x'], bbox['center_y']
                        item.bbox.size_x, item.bbox.size_y = bbox['size_x'], bbox['size_y']
                        hypothesis = ObjectHypothesisWithPose()
                        hypothesis.hypothesis.class_id = 'box'
                        hypothesis.hypothesis.score = 1.0
                        item.results.append(hypothesis)
                        array.detections.append(item)
                        publisher.publish(array)
                        sample['publish_delay_wall_s'] = time.monotonic() - latest['info_wall']

                    samples.append(sample)
                    last_sent = stamp_ns
                    sent += 1

                box_end = matrix_of(active)
                robot_after = matrix_of(robot)
                placements_log.append({
                    'condition': name, 'repeat': repeat, 'jitter_m': jitter, 'requested': spot, 'model': active,
                    'box_drift_m': float(np.linalg.norm(box_end[:3, 3] - box_start[:3, 3])),
                    'robot_drift_m': float(np.linalg.norm(robot_after[:3, 3] - robot_before[:3, 3])),
                    'box_settled_world': box_start})
                gz_request(args.world, 'remove', 'gz.msgs.Entity', f'name: "{active}" type: MODEL')
                poses.pop(active, None)
                active = None
                print(f'{name} repeat {repeat}: {sent} samples', flush=True)

        output['rtf_estimate'] = ((info_ns() - run_start[1]) / NS) / (time.monotonic() - run_start[0])
        # 마지막 결과가 기록될 시간을 준다
        end = time.monotonic() + args.drain
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except Exception as error:
        output['error'] = f'{type(error).__name__}: {error}'
    finally:
        if active:
            try:
                gz_request(args.world, 'remove', 'gz.msgs.Entity', f'name: "{active}" type: MODEL')
            except Exception as error:
                output['cleanup_error'] = str(error)

        node.destroy_node()
        rclpy.shutdown()

    output['placements'] = placements_log
    rows = []

    if args.c2_record and Path(args.c2_record).exists():
        results, rejected = index_record(read_jsonl(args.c2_record))
        rows = [evaluate_sample(sample, results, rejected) for sample in samples]
        output['summary'] = summarize(rows)

    output['samples'] = [dict(sample, evaluation=row) for sample, row in zip(samples, rows)] if rows else samples
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(clean(output), ensure_ascii=False, indent=1, allow_nan=False) + '\n',
                           encoding='utf-8')
    print(json.dumps(clean(output.get('summary', {})), ensure_ascii=False, indent=1))

    return 1 if 'error' in output else 0


# 명령행 인자
def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robot-id', default='robot_2', choices=['robot_1', 'robot_2'])
    parser.add_argument('--camera', default='front_rgbd', choices=list(CONDITIONS))
    parser.add_argument('--world', default='ax_test')
    parser.add_argument('--mode', default='gt_projection', choices=['gt_projection', 'observe'])
    parser.add_argument('--detection-topic', default='perception/detections_gt_projection',
                        help='namespace 기준 상대 토픽. C2 detection_topic과 같아야 한다')
    parser.add_argument('--conditions', help='기본: 카메라의 모든 조건')
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--samples', type=int, default=10)
    parser.add_argument('--jitter', type=float, default=0.02)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--rate-hz', type=float, default=2.0)
    parser.add_argument('--settle', type=float, default=1.0, help='상자 생성 뒤 안정화 sim 시간(s)')
    parser.add_argument('--drain', type=float, default=3.0, help='마지막 발행 뒤 C2 기록 대기 벽시계(s)')
    parser.add_argument('--c2-record', type=Path, required=True)
    parser.add_argument('--c2-params', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)

    if args.camera == 'arm_rgbd' and args.robot_id != 'robot_1':
        parser.error('arm_rgbd exists only on robot_1')

    table = CONDITIONS[args.camera]
    args.conditions = args.conditions or ','.join(table)
    unknown = [name for name in args.conditions.split(',') if name.strip() and name.strip() not in table]

    if unknown:
        parser.error(f'unknown conditions: {unknown}')

    if args.output.exists():
        parser.error('output exists; choose a new path')

    if min(args.repeats, args.samples) < 1 or args.rate_hz <= 0 or args.jitter < 0:
        parser.error('repeats/samples must be >= 1, rate-hz > 0, jitter >= 0')

    return args


# 저장된 결과 JSON의 표본을 C2 기록과 다시 대조해 새 파일로 쓴다(Gazebo·ROS 불필요)
def reevaluate(result_path, record_path, output_path):
    data = json.loads(Path(result_path).read_text(encoding='utf-8'))
    results, rejected = index_record(read_jsonl(record_path))
    samples = [{key: value for key, value in sample.items() if key != 'evaluation'} for sample in data['samples']]
    rows = [evaluate_sample(sample, results, rejected) for sample in samples]

    data['samples'] = [dict(sample, evaluation=row) for sample, row in zip(samples, rows)]
    data['summary'] = summarize(rows)
    data['reevaluated_from'] = str(result_path)
    Path(output_path).write_text(json.dumps(clean(data), ensure_ascii=False, indent=1, allow_nan=False) + '\n',
                                 encoding='utf-8')

    return 0


if __name__ == '__main__':
    if len(sys.argv) == 5 and sys.argv[1] == '--reevaluate':
        sys.exit(reevaluate(*sys.argv[2:]))

    sys.exit(run(parse_args()))
