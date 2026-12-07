# B2 #101: 원점에서 먼 launch 초기 위치의 AMCL 공분산 반올림 음수 처리(위치 비례 경계)를 ROS 없이 검사한다.
# 값은 S3 run 20261206_150502 robot_3 amcl_pose 관측값(cov[0] −8.19e-12, cov[1] −2.44e-12, 자세 map (−10.2, −2.4))이다.
# 같은 자세 입자 2000개·균일 가중의 pf 통계식(Σw·x·x/Σw − 평균², double 순차 누적) 재연값 −8.185e-12·−2.441e-12와 같다.
# 수정 전 코드(고정 경계 1e-12)에서는 FarPoseRoundoff 3개가 실패했다(evaluate가 LOST ESTIMATE_INVALID).
# FarPoseSafetyKept는 무효를 유효로 바꾸지 않는지 본다. 오프라인 판정(check_localization)도 같은 규칙인지 본다.
import importlib.util
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ax_localization/scripts'))

import localization_health as lh  # noqa: E402

spec = importlib.util.spec_from_file_location('check_localization',
                                              ROOT / 'src/ax_localization/scripts/check_localization.py')
CHECK = importlib.util.module_from_spec(spec)
spec.loader.exec_module(CHECK)

CONFIG = lh.merge_config()
FAR_POSE = (-10.2, -2.4, 0.0)        # 4대 구성 robot_3 launch 초기 위치(map)


# S3 robot_3 관측 공분산(행 우선 36개). yy는 같은 식 재연값(−1.279e-13), yaw는 0.
def s3_robot3_covariance():
    values = [0.0] * 36
    values[0] = -8.19e-12
    values[1] = values[6] = -2.44e-12
    values[7] = -1.279e-13
    return values


# 대각만 정한 공분산
def diagonal(xx, yy, yaw):
    values = [0.0] * 36
    values[0], values[7], values[35] = xx, yy, yaw
    return values


# 정상 입력(공분산·자세만 바꿔 넣는다). map_odom=초기 위치, odom=원점.
def inputs_with(covariance, pose=FAR_POSE, now=10.0):
    odom = (0.0, 0.0, 0.0)
    return lh.Inputs(
        scan_stamp=now - 0.1, odom_stamp=now - 0.02, odom_pose=odom,
        tf_valid_time=now - 0.1, map_odom=pose, tf_chain_ok=True,
        amcl_stamp=now - 0.1, amcl_pose=pose,
        amcl_covariance=tuple(covariance), amcl_odom_pose=odom, amcl_updates=3,
        actuation_state=lh.ACTUATION_STOPPED, actuation_valid=True, actuation_stamp=now - 0.05,
        amcl_active=True)


# 수정 전에 실패해야 하는 판별 시험
class FarPoseRoundoff(unittest.TestCase):

    # 먼 위치의 반올림 음수는 0으로 본다(무효가 아님).
    def test_far_pose_roundoff_is_zero(self):
        self.assertEqual(lh.covariance_std(s3_robot3_covariance(), FAR_POSE), (0.0, 0.0))

    # 판정은 LOST(ESTIMATE_INVALID)가 아니라 DEGRADED(COVARIANCE_COLLAPSED)다(OK 아님).
    def test_far_pose_is_collapsed_not_invalid(self):
        health = lh.evaluate(inputs_with(s3_robot3_covariance()), 10.0, CONFIG)

        self.assertNotIn('ESTIMATE_INVALID', health.reason)
        self.assertIn('COVARIANCE_COLLAPSED', health.reason)
        self.assertNotEqual(health.state, lh.OK)

    # 초기 위치 확인 상태면 INITIAL_SPREAD를 한 번 보낸다.
    def test_initial_spread_due(self):
        spread = lh.InitialSpread(CONFIG)
        std = lh.covariance_std(s3_robot3_covariance(), FAR_POSE)

        self.assertTrue(spread.due(True, True, std, FAR_POSE, True))


# 수정 전후 모두 통과해야 하는 안전 시험(무효를 유효로 바꾸지 않는다)
class FarPoseSafetyKept(unittest.TestCase):

    # 원점 근처의 −2e-12는 계속 무효(기존 test_b2_covariance_roundoff.test_boundary와 같음).
    def test_near_origin_kept(self):
        self.assertIsNone(lh.covariance_std(diagonal(-2e-12, 0.01, 0.01), (0.0, 0.0, 0.0)))

    # 먼 위치라도 경계를 넘는 음수(−1e-8)·NaN·inf는 무효.
    def test_far_pose_large_negative_kept(self):
        for values in (diagonal(-1e-8, 0.0, 0.0), diagonal(float('nan'), 0.0, 0.0),
                       diagonal(0.0, float('inf'), 0.0)):
            with self.subTest(values=values[:8]):
                self.assertIsNone(lh.covariance_std(values, FAR_POSE))

    # yaw 경계는 위치와 무관(기존 1e-12 유지).
    def test_yaw_bound_not_scaled(self):
        self.assertIsNone(lh.covariance_std(diagonal(0.0, 0.0, -2e-12), FAR_POSE))

    # 자세를 모르면(None) 기존 고정 경계만 쓴다.
    def test_without_pose_is_fixed_bound(self):
        self.assertIsNone(lh.covariance_std(s3_robot3_covariance()))


# 오프라인 판정(check_localization.covariance_std)이 실행 중 판정과 같은 규칙인지
class OfflineJudgeSameRule(unittest.TestCase):

    # 먼 위치 반올림 음수는 (0, 0), 자세 없으면 고정 경계로 무효.
    def test_far_pose(self):
        self.assertEqual(CHECK.covariance_std(s3_robot3_covariance(), FAR_POSE[:2]), (0.0, 0.0))
        self.assertEqual(CHECK.covariance_std(s3_robot3_covariance()), (None, None))

    # 고정 경계 안의 음수(yaw −1e-13)는 0으로 본다. 2026-12-06 이전 판은 모든 음수를 무효로 봤다.
    def test_small_negative_same_as_runtime(self):
        values = diagonal(0.01, 0.01, -1e-13)

        self.assertEqual(CHECK.covariance_std(values), (0.1, 0.0))
        self.assertEqual(CHECK.covariance_std(values), lh.covariance_std(values))

    # 큰 음수·NaN·길이 오류는 (None, None).
    def test_invalid_kept(self):
        for values in (diagonal(-1e-8, 0.0, 0.0), diagonal(float('nan'), 0.0, 0.0), [0.0] * 5):
            with self.subTest(values=values[:8]):
                self.assertEqual(CHECK.covariance_std(values, FAR_POSE[:2]), (None, None))

    # 기록 행의 x·y가 없거나 None이어도 고정 경계로 처리한다(오류 없음).
    def test_missing_pose_fields(self):
        self.assertEqual(CHECK.covariance_std(s3_robot3_covariance(), (None, None)), (None, None))


if __name__ == '__main__':
    unittest.main()
