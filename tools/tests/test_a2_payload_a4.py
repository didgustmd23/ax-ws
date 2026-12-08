# A2 하중 유지 시험(check_payload_a4.py)의 순수 함수를 가짜 측정값으로 검사한다. ROS·Gazebo 없이 실행한다.
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = ROOT / 'src/ax_control/scripts'
CRITERIA = ROOT / 'src/ax_control/config/payload_hold_criteria_dev.yaml'

sys.path.insert(0, str(SCRIPTS))

import check_payload_a4 as payload  # noqa: E402

POSES = ['reach_left', 'reach_right', 'reach_max']


# 판정에 필요한 값을 모두 채운 정상 실행 한 건
def good_case(**changes):
    case = {
        'scenario': 'H',
        'pose': 'reach_left',
        'label': 'H/reach_left/1',
        'box_mass_kg': 2.0,
        'expected_action': 'SUCCEEDED',
        'action': {'error_code': ''},
        'action_as_expected': True,
        'max_joint_states_vs_gazebo_rad': 2e-4,
        'agreement_tolerance_rad': 1e-3,
        'deviation_joint_states_rad': 0.01,
        'deviation_gazebo_rad': 0.011,
        'attach_signal_all': True,
        'box_slip_in_tcp_m': 0.001,
    }
    case.update(changes)

    return case


# 항목 id로 판정 결과를 찾는다
def result_of(items, item_id):
    return next(item['result'] for item in items if item['id'] == item_id)


class CriteriaFileTest(unittest.TestCase):
    # 저장소 기준 파일이 읽히고 승인 값(0.04 rad, 반복 3, 실패 0)과 같다
    def test_repository_criteria_values(self):
        criteria = payload.load_criteria(CRITERIA)

        self.assertEqual(criteria['max_hold_joint_deviation_rad'], 0.04)
        self.assertEqual(criteria['conditions']['repeats'], 3)
        self.assertEqual(criteria['max_failed_runs'], 0)
        self.assertEqual(criteria['conditions']['poses'], POSES)
        self.assertEqual(criteria['conditions']['masses_kg'], [0.0, 0.5, 1.0, 2.0])
        self.assertIn('A2-H6', criteria['record_only'])

    # 필수 키가 빠지거나 범위 밖이면 거부한다
    def test_invalid_criteria_rejected(self):
        base = yaml.safe_load(CRITERIA.read_text(encoding='utf-8'))

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'c.yaml'

            broken = dict(base)
            broken.pop('attach')
            path.write_text(yaml.safe_dump(broken))
            with self.assertRaises(ValueError):
                payload.load_criteria(path)

            broken = dict(base, max_hold_joint_deviation_rad=0.0)
            path.write_text(yaml.safe_dump(broken))
            with self.assertRaises(ValueError):
                payload.load_criteria(path)

    # 기본 인자는 기준 조건과 같고, 다르면 항목 이름을 돌려준다
    def test_condition_mismatch(self):
        criteria = payload.load_criteria(CRITERIA)
        arguments = payload.build_parser().parse_args(['--arm-limits-file', str(CRITERIA)])

        self.assertEqual(
            payload.condition_mismatch(arguments.masses, arguments.poses, arguments.repeats, arguments.hold, criteria),
            [],
        )
        self.assertEqual(
            payload.condition_mismatch([0, 2], POSES, 1, 1.0, criteria),
            ['masses_kg', 'repeats', 'hold_seconds'],
        )


class JudgeCaseTest(unittest.TestCase):
    # 저장소 기준 파일을 읽어 둔다
    def setUp(self):
        self.criteria = payload.load_criteria(CRITERIA)

    # 정상 실행은 구조·A2-H1·A2-H2가 PASS이고 기록 항목은 recorded다
    def test_good_case_passes(self):
        items = payload.judge_case(good_case(), self.criteria)

        self.assertEqual(result_of(items, 'A2-H1'), payload.PASS)
        self.assertEqual(result_of(items, 'A2-H2'), payload.PASS)
        self.assertEqual(result_of(items, 'A2-H4'), payload.RECORDED)
        self.assertFalse(payload.case_failed({'judgment': items}))

    # 처짐은 두 경로 중 하나만 넘어도 FAIL이다(경계 0.04는 PASS)
    def test_deviation_limit_each_path(self):
        self.assertEqual(result_of(payload.judge_case(good_case(deviation_gazebo_rad=0.0401), self.criteria), 'A2-H1'), payload.FAIL)
        self.assertEqual(result_of(payload.judge_case(good_case(deviation_joint_states_rad=0.05), self.criteria), 'A2-H1'), payload.FAIL)
        self.assertEqual(result_of(payload.judge_case(good_case(deviation_joint_states_rad=0.04), self.criteria), 'A2-H1'), payload.PASS)

    # 측정값이 없으면 PASS로 두지 않는다
    def test_missing_measurement_fails(self):
        case = good_case()
        del case['deviation_gazebo_rad']
        del case['box_slip_in_tcp_m']
        items = payload.judge_case(case, self.criteria)

        self.assertEqual(result_of(items, 'A2-H1'), payload.FAIL)
        self.assertEqual(result_of(items, 'A2-H2'), payload.FAIL)

    # 부착은 신호와 Gazebo 위치를 모두 요구하고, 하중이 없으면 해당 없음이다
    def test_attach_needs_both_paths(self):
        self.assertEqual(result_of(payload.judge_case(good_case(attach_signal_all=False), self.criteria), 'A2-H2'), payload.FAIL)
        self.assertEqual(result_of(payload.judge_case(good_case(box_slip_in_tcp_m=0.02), self.criteria), 'A2-H2'), payload.FAIL)
        self.assertEqual(result_of(payload.judge_case(good_case(box_mass_kg=0.0), self.criteria), 'A2-H2'), payload.NOT_APPLICABLE)

    # 기대와 다른 Action 결과·관측 불일치·중단은 실행 실패다
    def test_structural_failures(self):
        items = payload.judge_case(good_case(action_as_expected=False), self.criteria)
        self.assertEqual(result_of(items, 'STRUCT-ACTION'), payload.FAIL)

        items = payload.judge_case(good_case(max_joint_states_vs_gazebo_rad=None), self.criteria)
        self.assertEqual(result_of(items, 'STRUCT-AGREEMENT'), payload.FAIL)

        self.assertTrue(payload.case_failed({'aborted': '표본 없음', 'judgment': []}))


class JudgeStageTest(unittest.TestCase):
    # 반복 수가 모자라거나 실패가 있으면 해당 묶음만 A2-H3 FAIL이다
    def test_repeats_and_failures(self):
        criteria = payload.load_criteria(CRITERIA)
        cases = []

        for repeat in range(3):
            for pose in POSES:
                case = good_case(pose=pose, label=f'H/{pose}/{repeat}')
                case['judgment'] = payload.judge_case(case, criteria)
                cases.append(case)

        for repeat in range(2):
            case = good_case(scenario='C', pose=None, label=f'C/{repeat}')
            case['judgment'] = payload.judge_case(case, criteria)
            cases.append(case)

        bad = good_case(scenario='P', pose=None, label='P/1', deviation_gazebo_rad=0.1)
        bad['judgment'] = payload.judge_case(bad, criteria)
        cases.append(bad)

        groups = payload.judge_stage(cases, ['H', 'C', 'P'], 3, POSES, criteria)
        by_key = {(group['scenario'], group['pose']): group for group in groups}

        for pose in POSES:
            self.assertEqual(by_key[('H', pose)]['result'], payload.PASS)

        self.assertEqual(by_key[('C', None)]['result'], payload.FAIL)
        self.assertEqual(by_key[('C', None)]['runs'], 2)
        self.assertEqual(by_key[('P', None)]['failed'], ['P/1'])


class MeasureHelpersTest(unittest.TestCase):
    # 최대 편차와 자세 이동·yaw 변화를 계산한다
    def test_deviation_and_drift(self):
        self.assertAlmostEqual(payload.max_deviation([[0.0, 0.1], [0.02, 0.07]], [0.0, 0.1]), 0.03)
        self.assertEqual(payload.max_deviation([], [0.0]), math.inf)

        first = np.eye(4)
        second = np.eye(4)
        second[:3, 3] = [0.003, 0.004, 0.0]
        angle = 0.01
        second[:2, :2] = [[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]]
        drift = payload.pose_drift([first, second])

        self.assertAlmostEqual(drift['translation_m'], 0.005)
        self.assertAlmostEqual(drift['yaw_rad'], angle)
        self.assertIsNone(payload.pose_drift([])['translation_m'])

        planar = payload.planar_drift([(0.0, 0.0, math.pi - 0.01), (0.0, 0.002, -math.pi + 0.01)])
        self.assertAlmostEqual(planar['translation_m'], 0.002)
        self.assertAlmostEqual(planar['yaw_rad'], 0.02)

    # A4 기록 요약: STOPPED 비율, 사유 모음, 기준 시각 뒤 첫 STOPPED
    def test_summarize_actuation(self):
        samples = [
            {'stamp': 1.0, 'state': 'STOPPING', 'arm_allowed': True, 'valid': True, 'block_reasons': []},
            {'stamp': 1.4, 'state': 'STOPPED', 'arm_allowed': True, 'valid': True, 'block_reasons': []},
            {'stamp': 2.0, 'state': 'STOPPED', 'arm_allowed': False, 'valid': True, 'block_reasons': ['SAFETY_STOP']},
            {'stamp': 9.0, 'state': 'RUNNING', 'arm_allowed': True, 'valid': True, 'block_reasons': []},
        ]
        summary = payload.summarize_actuation(samples, 1.0, 2.0, reference_time=1.1)

        self.assertEqual(summary['samples'], 3)
        self.assertAlmostEqual(summary['stopped_fraction'], 2 / 3)
        self.assertEqual(summary['block_reasons'], ['SAFETY_STOP'])
        self.assertAlmostEqual(summary['first_stopped_after_reference_s'], 0.3)
        self.assertIsNone(payload.summarize_actuation([], 0, 1)['stopped_fraction'])

    # 가짜 권한은 계약 형식(소문자 16진수 32자, 세대 1)이고 실행마다 다르다
    def test_authority_format(self):
        first = payload.make_authority('t1')
        second = payload.make_authority('t1')

        self.assertRegex(first['goal_id'], r'^[0-9a-f]{32}$')
        self.assertNotEqual(first['goal_id'], second['goal_id'])
        self.assertEqual(first['lease_generation'], 1)
        self.assertRegex(first['execution_id'], r'^[A-Za-z0-9_\-.:@]+$')

    # 인자 검사: 한계 파일 필수, 알 수 없는 자세·질량 범위 거부
    def test_validate_arguments(self):
        parser = payload.build_parser()

        with self.assertRaises(SystemExit):
            parser.parse_args([])

        arguments = parser.parse_args(['--arm-limits-file', '/nonexistent', '--poses', 'reach_up', '--masses', '9'])
        problems = payload.validate_arguments(arguments, {'reach_left': []}, 5.0)

        self.assertEqual(len(problems), 3)

    # numpy·inf 값이 JSON 호환 값으로 바뀐다
    def test_to_json(self):
        value = payload.to_json({'a': np.float64(1.5), 'b': math.inf, 'c': np.arange(2), 'd': {1}})

        self.assertEqual(value, {'a': 1.5, 'b': None, 'c': [0, 1], 'd': [1]})


class PResultTest(unittest.TestCase):
    ABORTED = 6
    SUCCEEDED = 4

    # 사유 없는 이전 형식 SAFETY_STOP + ABORTED는 기대 일치다
    def test_legacy_code_matches(self):
        self.assertTrue(payload.p_result_as_expected(self.ABORTED, 'SAFETY_STOP'))
        self.assertEqual(payload.safety_stop_reason('SAFETY_STOP'), '')

    # A4의 STOP_REQUIRED 사유 형식은 기대 일치다
    def test_stop_required_reason_matches(self):
        code = 'SAFETY_STOP:SAFETY_LEVEL_STOP_REQUIRED'

        self.assertTrue(payload.p_result_as_expected(self.ABORTED, code))
        self.assertEqual(payload.safety_stop_reason(code), 'SAFETY_LEVEL_STOP_REQUIRED')

    # 시험이 걸지 않은 다른 사유의 SAFETY_STOP은 기대 일치가 아니다
    def test_other_reasons_do_not_match(self):
        for reason in ('SAFETY_STAMP_FUTURE', 'ARM_NOT_ALLOWED', 'ACTUATION_RECEIPT_STALE'):
            code = f'SAFETY_STOP:{reason}'

            self.assertFalse(payload.p_result_as_expected(self.ABORTED, code), code)
            self.assertEqual(payload.safety_stop_reason(code), reason)

        self.assertFalse(payload.p_result_as_expected(self.ABORTED, 'SAFETY_STOPPED'))
        self.assertFalse(payload.p_result_as_expected(self.ABORTED, 'ACTUATION_STOP_UNCONFIRMED'))

    # ABORTED가 아니면 코드가 맞아도 기대 일치가 아니다
    def test_status_not_aborted(self):
        for status in (self.SUCCEEDED, 5, 0):
            self.assertFalse(payload.p_result_as_expected(status, 'SAFETY_STOP:SAFETY_LEVEL_STOP_REQUIRED'))

    # 빈 코드·None은 기대 일치가 아니고 사유도 없다
    def test_empty_code(self):
        self.assertFalse(payload.p_result_as_expected(self.ABORTED, ''))
        self.assertFalse(payload.p_result_as_expected(self.ABORTED, None))
        self.assertIsNone(payload.safety_stop_reason(''))
        self.assertIsNone(payload.safety_stop_reason(None))

    # 이동 목표를 알려진 자세 이름으로 바꾼다
    def test_pose_name_of(self):
        poses = {'neutral': [0.0, 0.0], 'lift': [0.5, -0.3]}

        self.assertEqual(payload.pose_name_of([0.5, -0.3], poses), 'lift')
        self.assertIsNone(payload.pose_name_of([0.5, -0.2], poses))


if __name__ == '__main__':
    unittest.main()
