"""C2 면 축·크기·중심(최소 면적 사각형)을 합성 깊이로 검사한다. ROS·Gazebo 없이 실행한다."""
# [검사 범위] 합성 평면(정사각·직사각, 면 안 회전·기울기·깊이 잡음)의 축·크기·중심 계산만 본다.
# 허용오차(축 0.5°, 크기 5 mm, 중심 2 mm)는 이 합성 조건의 개발 시험값이며 운영 정확도 기준이 아니다.
import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ax_perception/scripts'))
sys.path.insert(0, str(ROOT / 'tools/tests'))

from test_c2_surface import TEST_SETTINGS, blank, draw_rectangle, estimate, tight_roi, unit  # noqa: E402

ANGLES_DEG = (0.0, 13.0, 34.0, 45.0)
AXIS_TOLERANCE_DEG = 0.5
SIZE_TOLERANCE_M = 0.005
CENTER_TOLERANCE_M = 0.002


# 법선에 수직인 면 안 기준축 두 개(회전 0°의 변 방향)
def face_axes(normal):
    normal = unit(normal)
    seed = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    first = unit(seed - (seed @ normal) * normal)

    return first, np.cross(normal, first)


# 면 안에서 angle_deg만큼 돌린 변 방향(길이 축, 폭 축)
def rotated_edges(normal, angle_deg):
    first, second = face_axes(normal)
    angle = math.radians(angle_deg)
    long_edge = math.cos(angle) * first + math.sin(angle) * second

    return long_edge, np.cross(unit(normal), long_edge)


# 깊이 잡음(가우시안, 시드 고정). NaN은 그대로 둔다
def noisy(depth, sigma_m, seed):
    rng = np.random.default_rng(seed)
    noise = rng.normal(0.0, sigma_m, size=depth.shape).astype(np.float32)

    return np.where(np.isfinite(depth), depth + noise, depth).astype(np.float32)


# 사각형 면 하나를 그리고 계산한다
def observe(center, normal, angle_deg, length, width, sigma_m=0.0, seed=1, settings=TEST_SETTINGS):
    long_edge, _ = rotated_edges(normal, angle_deg)
    depth = draw_rectangle(blank(), center, normal, long_edge, length, width)

    if sigma_m > 0:
        depth = noisy(depth, sigma_m, seed)

    return estimate(depth, tight_roi(depth), settings), long_edge


# 축 오차(도): 정사각은 두 변 중 가까운 쪽(90° 모호), 직사각은 긴 변
def axis_error_deg(tangent, long_edge, normal, square):
    candidates = [long_edge] + ([np.cross(unit(normal), long_edge)] if square else [])

    return min(math.degrees(math.acos(min(1.0, abs(float(unit(tangent) @ unit(edge)))))) for edge in candidates)


class MinimumAreaRectangle(unittest.TestCase):

    # 정면·기울어진 면 × 정사각·직사각 × 회전 0·13·34·45°, 깊이 잡음 0·1 mm
    def test_axis_size_center_across_rotations(self):
        cases = []

        for normal, center in (((0, 0, -1), (0.03, -0.02, 1.2)),
                               ((0.0, -math.sin(math.radians(30)), -math.cos(math.radians(30))), (0.0, 0.05, 1.1))):
            for length, width in ((0.20, 0.20), (0.30, 0.20)):
                for angle in ANGLES_DEG:
                    for sigma in (0.0, 0.001):
                        cases.append((normal, center, length, width, angle, sigma))

        for index, (normal, center, length, width, angle, sigma) in enumerate(cases):
            with self.subTest(normal=normal, size=(length, width), angle=angle, sigma=sigma):
                result, long_edge = observe(center, normal, angle, length, width, sigma, seed=index)
                square = length == width

                self.assertEqual(result.status, 'VALID', result.reasons)
                self.assertLessEqual(axis_error_deg(result.tangent, long_edge, normal, square), AXIS_TOLERANCE_DEG)
                self.assertLessEqual(abs(result.width_m - length), SIZE_TOLERANCE_M)
                self.assertLessEqual(abs(result.depth_m - width), SIZE_TOLERANCE_M)
                self.assertLessEqual(float(np.linalg.norm(np.asarray(result.center) - center)), CENTER_TOLERANCE_M)

    # 출력 규약: width ≥ depth, 단위·직교 축, across = normal × tangent, tangent 부호 규칙, 정사각만 축 모호
    def test_output_conventions(self):
        for length, width, ambiguous in ((0.20, 0.20, True), (0.30, 0.20, False)):
            for angle in ANGLES_DEG:
                with self.subTest(size=(length, width), angle=angle):
                    result, _ = observe((0.0, 0.0, 1.2), (0, 0, -1), angle, length, width)

                    self.assertGreaterEqual(result.width_m, result.depth_m)
                    self.assertEqual(result.axis_ambiguous, ambiguous)
                    np.testing.assert_allclose(np.linalg.norm(result.tangent), 1.0, atol=1e-9)
                    self.assertLess(abs(float(np.dot(result.normal, result.tangent))), 1e-9)
                    np.testing.assert_allclose(np.cross(result.normal, result.tangent), result.across, atol=1e-9)

                    tangent = result.tangent
                    self.assertTrue(tangent[0] > 1e-12 or (abs(tangent[0]) <= 1e-12 and tangent[1] >= 0))

    # 같은 입력은 같은 결과(결정적)
    def test_deterministic(self):
        first, _ = observe((0.0, 0.0, 1.2), (0, 0, -1), 34.0, 0.2, 0.2, 0.001, seed=3)
        again, _ = observe((0.0, 0.0, 1.2), (0, 0, -1), 34.0, 0.2, 0.2, 0.001, seed=3)

        self.assertEqual((first.center, first.tangent, first.width_m, first.depth_m),
                         (again.center, again.tangent, again.width_m, again.depth_m))

    # extent_percentile 의미 유지: 사각형 축 방향 각각 [p, 100−p] 백분위 범위. 균등 분포면 길이 × (1 − 2p/100)
    def test_extent_percentile_trims_along_rectangle_axes(self):
        settings = replace(TEST_SETTINGS, extent_percentile=5.0)
        result, long_edge = observe((0.0, 0.0, 1.2), (0, 0, -1), 34.0, 0.30, 0.20, settings=settings)

        self.assertAlmostEqual(result.width_m, 0.30 * 0.90, delta=0.004)
        self.assertAlmostEqual(result.depth_m, 0.20 * 0.90, delta=0.004)
        self.assertLessEqual(axis_error_deg(result.tangent, long_edge, (0, 0, -1), False), AXIS_TOLERANCE_DEG)
        np.testing.assert_allclose(result.center, (0.0, 0.0, 1.2), atol=CENTER_TOLERANCE_M)


if __name__ == '__main__':
    unittest.main()
