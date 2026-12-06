"""check_c2_known_pose의 투영·기준값·대조·요약 순수 계산을 검사한다. ROS·Gazebo 없이 실행한다."""
# [검사 범위] 합성 자세로 기하 계산만 확인한다. 실제 C2 정확도나 C1 검출 성능을 검증하지 않는다.
import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))

import check_c2_known_pose as tool  # noqa: E402

FOCAL = 320 / math.tan(math.pi / 6)
K = [FOCAL, 0, 320, 0, FOCAL, 240, 0, 0, 1]
# base_link → 광학 frame(광학 +Z = base +X, +X = base -Y, +Y = base -Z), 장착 (0.57, -0.10, 0.14)
OPTICAL = np.array([[0, 0, 1, 0.57], [-1, 0, 0, -0.10], [0, -1, 0, 0.14], [0, 0, 0, 1]], dtype=float)


# 로봇 world 자세(높이 z, yaw)
def robot_pose(x=0.0, y=0.0, z=0.1, yaw=0.0):
    return tool.pose_matrix((x, y, z), tool.yaw_quat(yaw))


class GeometryTest(unittest.TestCase):

    # 사원수 변환과 역변환이 항등을 만든다
    def test_pose_inverse(self):
        matrix = tool.pose_matrix((1.0, -2.0, 0.5), tool.yaw_quat(0.7))
        np.testing.assert_allclose(matrix @ tool.invert(matrix), np.eye(4), atol=1e-12)

    # 정규화되지 않은 사원수도 회전 행렬이 되고, 0 사원수는 거부한다
    def test_quat_normalization(self):
        rotation = tool.quat_matrix((0, 0, 2, 2))
        np.testing.assert_allclose(rotation @ rotation.T, np.eye(3), atol=1e-12)

        with self.assertRaises(ValueError):
            tool.quat_matrix((0, 0, 0, 0))

    # 상자 면 6개: 중심이 반변 거리, 법선이 바깥, 면 크기
    def test_box_faces(self):
        faces = {face['face']: face for face in tool.box_faces(np.eye(4), (0.3, 0.25, 0.24))}
        np.testing.assert_allclose(faces['+x']['center'], [0.15, 0, 0])
        np.testing.assert_allclose(faces['-z']['normal'], [0, 0, -1])
        self.assertEqual(faces['+x']['dims_m'], [0.25, 0.24])
        self.assertEqual(faces['+z']['dims_m'], [0.3, 0.25])

    # 광축 위 정면 상자: 가장 정면인 면은 -x(로봇을 향한 면)이고 입사각 ≈ 0
    def test_reference_front_face(self):
        robot = robot_pose(z=0.0)
        camera_origin = (robot @ OPTICAL)[:3, 3]
        box = tool.pose_matrix((camera_origin[0] + 1.1, camera_origin[1], camera_origin[2]), (0, 0, 0, 1))
        ref = tool.reference(box, robot, OPTICAL)
        front = ref['camera_faces'][0]

        self.assertEqual(front['face'], '-x')
        self.assertAlmostEqual(front['incidence_deg'], 0.0, places=6)
        np.testing.assert_allclose(front['center'], [0, 0, 1.0], atol=1e-12)
        np.testing.assert_allclose(front['normal'], [0, 0, -1], atol=1e-12)
        # 같은 면의 base 좌표계 기준값
        base_front = ref['base_faces'][0]
        np.testing.assert_allclose(base_front['center'], [0.57 + 1.0, -0.10, 0.14], atol=1e-12)
        np.testing.assert_allclose(base_front['normal'], [-1, 0, 0], atol=1e-12)
        # 카메라와 같은 높이의 정면 상자는 윗면·옆면이 시선과 평행이라 보이지 않는다
        self.assertEqual([face['face'] for face in ref['camera_faces']], ['-x'])

    # 카메라보다 낮은 상자는 윗면도 보인다. yaw 40°면 두 옆면이 보이고 정면 순서가 바뀐다
    def test_visible_faces_rotated_and_below(self):
        robot = robot_pose(z=0.2)
        box = tool.pose_matrix((1.8, -0.10, 0.10), tool.yaw_quat(math.radians(40)))
        faces = tool.reference(box, robot, OPTICAL)['camera_faces']
        names = [face['face'] for face in faces]

        self.assertIn('+z', names)
        self.assertIn('-x', names)
        self.assertEqual(names[0], '-x')
        self.assertTrue(all(face['incidence_deg'] < 90 for face in faces))
        self.assertNotIn('-z', names)

    # 정면 상자 투영 bbox: 대칭 중심, 폭 = f·0.2/1.0
    def test_project_bbox_centered(self):
        corners = tool.box_corners((0.2, 0.2, 0.2)) + [0, 0, 1.1]
        bbox = tool.project_bbox(corners, K, 640, 480)

        self.assertAlmostEqual(bbox['center_x'], 320.0)
        self.assertAlmostEqual(bbox['center_y'], 240.0)
        self.assertAlmostEqual(bbox['size_x'], FOCAL * 0.2 / 1.0)
        self.assertFalse(bbox['clipped'])

    # 영상 밖은 잘리고 clipped, near 뒤 꼭짓점이나 완전히 밖이면 None
    def test_project_bbox_clip_and_reject(self):
        corners = tool.box_corners((0.2, 0.2, 0.2)) + [0.6, 0, 1.0]
        bbox = tool.project_bbox(corners, K, 640, 480)

        self.assertTrue(bbox['clipped'])
        self.assertLessEqual(bbox['center_x'] + bbox['size_x'] / 2, 640.0)
        self.assertIsNone(tool.project_bbox(tool.box_corners((0.2, 0.2, 0.2)) + [0, 0, 0.1], K, 640, 480))
        self.assertIsNone(tool.project_bbox(tool.box_corners((0.2, 0.2, 0.2)) + [5, 0, 1.0], K, 640, 480))

    # 배치: 앞면 중심이 카메라에서 로봇 전방 distance, yaw는 로봇 yaw + 조건 yaw, jitter 반영
    def test_placement(self):
        robot = robot_pose(x=-6.8, y=0.0, z=0.1, yaw=math.radians(30))
        condition = {'distance_m': 1.2, 'lateral_m': 0.3, 'yaw_deg': 20.0}
        spot = tool.placement(robot, OPTICAL[:3, 3], condition, (0.01, -0.02))
        camera = tool.apply(robot, OPTICAL[:3, 3])[0]
        forward = np.array([math.cos(math.radians(30)), math.sin(math.radians(30))])
        left = np.array([-forward[1], forward[0]])
        expected = camera[:2] + forward * (1.2 + 0.1 + 0.01) + left * (0.3 - 0.02)

        np.testing.assert_allclose([spot['x'], spot['y']], expected, atol=1e-12)
        self.assertAlmostEqual(spot['yaw'], math.radians(50))
        self.assertAlmostEqual(spot['z'], 0.102)

    # 픽셀 배치: 아래를 보는 카메라의 광선이 윗면 평면(z 0.202)과 만나는 점, 다시 투영하면 같은 픽셀
    def test_placement_pixel(self):
        down = np.array([[1, 0, 0, 0.3], [0, -1, 0, 0.5], [0, 0, -1, 1.4], [0, 0, 0, 1]], dtype=float)
        condition = {'pixel': (400, 300), 'yaw_deg': 30.0}
        spot = tool.placement_pixel(down, K, condition, (0.0, 0.0), 0.1)
        top = np.array([spot['x'], spot['y'], 0.202])
        in_camera = tool.apply(tool.invert(down), top)[0]

        self.assertAlmostEqual(spot['z'], 0.102)
        self.assertAlmostEqual(spot['yaw'], 0.1 + math.radians(30))
        self.assertAlmostEqual(FOCAL * in_camera[0] / in_camera[2] + 320, 400)
        self.assertAlmostEqual(FOCAL * in_camera[1] / in_camera[2] + 240, 300)
        # jitter는 world x·y에 그대로 더한다
        moved = tool.placement_pixel(down, K, condition, (0.01, -0.02), 0.1)
        self.assertAlmostEqual(moved['x'] - spot['x'], 0.01)
        self.assertAlmostEqual(moved['y'] - spot['y'], -0.02)

    # 위를 보는 카메라는 윗면 평면에 닿지 않아 거부
    def test_placement_pixel_rejects_upward(self):
        up = np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 1.4], [0, 0, 0, 1]], dtype=float)

        with self.assertRaises(ValueError):
            tool.placement_pixel(up, K, {'pixel': (320, 240), 'yaw_deg': 0.0}, (0, 0), 0.0)

    # 아래를 보는 카메라에서 바닥 상자의 가장 정면인 면은 윗면(+z)
    def test_top_face_from_above(self):
        down = np.array([[1, 0, 0, 0.0], [0, -1, 0, 0.0], [0, 0, -1, 1.4], [0, 0, 0, 1]], dtype=float)
        box = tool.pose_matrix((0.05, 0.0, 0.1), (0, 0, 0, 1))
        faces = tool.reference(box, np.eye(4), down)['camera_faces']

        self.assertEqual(faces[0]['face'], '+z')

    # jitter: 시드 고정 재현, 범위 안
    def test_jitters(self):
        first = tool.jitters(3, 0.02, 7)

        self.assertEqual(first, tool.jitters(3, 0.02, 7))
        self.assertTrue(all(abs(value) <= 0.02 for pair in first for value in pair))


class CompareTest(unittest.TestCase):

    # 기준 면 1개(정면, 카메라 1 m)
    def faces(self):
        return tool.visible_faces(tool.box_faces(tool.pose_matrix((0, 0, 1.1), (0, 0, 0, 1)), (0.2, 0.2, 0.2)))

    # 오차 분해: 법선 방향·면 안 성분, 각 오차, 크기 오차
    def test_compare_errors(self):
        normal = [math.sin(math.radians(3)), 0, -math.cos(math.radians(3))]
        result = tool.compare_surface([0.01, 0.0, 0.995], normal, 0.21, 0.19, self.faces())

        self.assertEqual(result['face'], '-z')
        self.assertTrue(result['face_match'])
        self.assertAlmostEqual(result['center_error_normal_m'], 0.005)
        self.assertAlmostEqual(result['center_error_in_plane_m'], 0.01)
        self.assertAlmostEqual(result['center_error_m'], math.hypot(0.01, 0.005))
        self.assertAlmostEqual(result['normal_error_deg'], 3.0)
        np.testing.assert_allclose(result['size_error_m'], [0.01, -0.01], atol=1e-12)

    # 다른 면을 맞춘 경우 face_match=False, 대응 면 기준 오차
    def test_compare_other_face(self):
        faces = tool.visible_faces(tool.box_faces(
            tool.pose_matrix((0, -0.3, 1.1), (0, 0, 0, 1)), (0.2, 0.2, 0.2)))
        side = next(face for face in faces if face['face'] != faces[0]['face'])
        result = tool.compare_surface(side['center'], side['normal'], 0.2, 0.2, faces)

        self.assertFalse(result['face_match'])
        self.assertEqual(result['face'], side['face'])
        self.assertAlmostEqual(result['center_error_m'], 0.0)

    # JSON에서 다시 읽은 목록 형태의 면도 같은 결과
    def test_compare_list_faces(self):
        faces = self.faces()
        listed = [dict(face, center=face['center'].tolist(), normal=face['normal'].tolist()) for face in faces]

        self.assertEqual(tool.compare_surface([0.01, 0, 1.0], [0, 0, -1], 0.2, 0.2, listed),
                         tool.compare_surface([0.01, 0, 1.0], [0, 0, -1], 0.2, 0.2, faces))

    # 보이는 면 없음
    def test_compare_no_face(self):
        self.assertEqual(tool.compare_surface([0, 0, 1], [0, 0, -1], 0.2, 0.2, [])['status'], 'NO_VISIBLE_FACE')

    # C2 기록 대조: VALID·평면 거절·배열 거절·기록 없음과 요약 집계
    def test_evaluate_and_summarize(self):
        faces = self.faces()
        base = [dict(face) for face in faces]
        samples = [{'condition': 'F2', 'repeat': 0, 'stamp_ns': stamp, 'camera_faces': faces, 'base_faces': base}
                   for stamp in (10, 20, 30, 40, 50)]
        plane = {'status': 'VALID', 'reasons': [], 'center': [0, 0, 1.0], 'normal': [0, 0, -1],
                 'width_m': 0.2, 'depth_m': 0.2, 'quality': {}}
        rows = [
            {'event': 'detection_result', 'stamp_ns': 10, 'ros_now_ns': 10 + NS // 10, 'link_status': 'LINKED',
             'reasons': [], 'plane_fit': plane, 'wait_wall_s': 0.01, 'array_compute_s': 0.02,
             'transform': {'status': 'OK', 'observation': plane}},
            {'event': 'detection_result', 'stamp_ns': 20, 'ros_now_ns': 20, 'link_status': 'LINKED', 'reasons': [],
             'plane_fit': {'status': 'REJECTED', 'reasons': ['MULTIPLE_PLANES']}, 'transform': {}},
            {'event': 'detection_result', 'stamp_ns': 40, 'ros_now_ns': 40, 'link_status': 'REJECTED',
             'reasons': ['BACKGROUND_MIXED'], 'plane_fit': {'status': 'REJECTED', 'reasons': ['BACKGROUND_MIXED']}},
            {'event': 'detection_array_rejected', 'stamp_ns': 30, 'reasons': ['NO_MATCHING_FRAME_TIMEOUT:missing=all']},
            {'event': 'state', 'counts': {}},
        ]
        results, rejected = tool.index_record(rows)
        evaluated = [tool.evaluate_sample(sample, results, rejected) for sample in samples]

        self.assertEqual([row['outcome'] for row in evaluated],
                         ['VALID', 'PLANE_REJECTED', 'ARRAY_REJECTED', 'PLANE_REJECTED', 'NO_RECORD'])
        # 연결·평면 사유의 같은 코드는 한 번만 센다
        self.assertEqual(evaluated[3]['reasons'], ['BACKGROUND_MIXED'])
        self.assertEqual(evaluated[2]['reasons'], ['NO_MATCHING_FRAME_TIMEOUT'])
        self.assertAlmostEqual(evaluated[0]['latency_sim_s'], 0.1)

        summary = tool.summarize(evaluated)['F2']

        self.assertEqual(summary['published'], 5)
        self.assertEqual(summary['valid'], 1)
        self.assertEqual(summary['c2_results'], 3)
        self.assertEqual(summary['link_status'], {'LINKED': 2, 'REJECTED': 1})
        self.assertEqual(summary['reasons'],
                         {'MULTIPLE_PLANES': 1, 'NO_MATCHING_FRAME_TIMEOUT': 1, 'BACKGROUND_MIXED': 1})
        self.assertAlmostEqual(summary['camera_center_error_m']['max'], 0.0)
        self.assertEqual(summary['base_center_error_m']['n'], 1)

    # JSON 정리: 비유한 값은 null, numpy는 파이썬 값
    def test_clean(self):
        value = tool.clean({'a': np.float64('nan'), 'b': np.arange(2), 'c': (np.int64(3), math.inf)})

        self.assertEqual(value, {'a': None, 'b': [0, 1], 'c': [3, None]})

    # SDF 사본이 월드 상자와 같은 크기·질량·색을 쓴다
    def test_box_sdf(self):
        sdf = tool.box_sdf('c2_known_box_x')

        self.assertIn('<size>0.2 0.2 0.2</size>', sdf)
        self.assertIn('<mass>0.36</mass>', sdf)
        self.assertIn(tool.BOX_DIFFUSE, sdf)
        self.assertIn('<static>false</static>', sdf)

    # 인자 검사: 알 수 없는 조건 거부
    def test_parse_args(self):
        with self.assertRaises(SystemExit):
            tool.parse_args(['--c2-record', '/tmp/none.jsonl', '--output', '/tmp/__c2_none__.json',
                             '--conditions', 'F9'])

        # 팔 카메라는 robot_1만, 조건 기본값은 카메라별 목록
        with self.assertRaises(SystemExit):
            tool.parse_args(['--c2-record', '/tmp/none.jsonl', '--output', '/tmp/__c2_none__.json',
                             '--camera', 'arm_rgbd'])

        args = tool.parse_args(['--c2-record', '/tmp/none.jsonl', '--output', '/tmp/__c2_none__.json',
                                '--camera', 'arm_rgbd', '--robot-id', 'robot_1'])
        self.assertEqual(args.conditions, 'A1,A2,A3,A4')

        with self.assertRaises(SystemExit):
            tool.parse_args(['--c2-record', '/tmp/none.jsonl', '--output', '/tmp/__c2_none__.json',
                             '--camera', 'arm_rgbd', '--robot-id', 'robot_1', '--conditions', 'F1'])


NS = tool.NS

if __name__ == '__main__':
    unittest.main()
