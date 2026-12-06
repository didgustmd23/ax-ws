"""C2 표면 관측 메시지 변환(c2_surface_message.py, #123)을 검사한다.

[검사 범위] 합성 깊이 관측(test_c2_surface fixture)으로 발행 필드 생성 → 실제 ax_interfaces 메시지 → 역변환 →
C2 어댑터 → C3 handoff 입구까지 같은 프로세스에서 확인한다. DDS 통신은 test_c2_surface_node_process 등 별도 시험 범위다.
대응 판정·질량 등 어댑터 외부 값은 시험 fixture이며 실제 C4 판정이 아니다.
"""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ax_perception/scripts'))
sys.path.insert(0, str(ROOT / 'tools/tests'))
sys.path.insert(0, str(ROOT / 'src/ax_grasp_planner'))

import c2_detection_link as link  # noqa: E402
import c2_surface_message as sm  # noqa: E402
import test_c2_surface as fixture  # noqa: E402

se = fixture.se
TARGET = 'robot_1/base_link'
LIMIT = fixture.ADAPTER_TEXT_LIMIT

try:
    from ax_interfaces.msg import SurfaceObservation
except ImportError:   # 생략은 통과가 아니다: ax_interfaces를 빌드한 install을 source하고 실행한다
    SurfaceObservation = None


# 관측 하나를 검출 연결 결과로 감싼다(bbox·검출 ID는 시험값)
def link_result(observation, index=0, detection_id='trk-1'):
    status = 'LINKED' if observation is not None and observation.valid else 'REJECTED'
    reasons = tuple(observation.reasons) if observation is not None else ('BBOX_INVALID',)

    return link.LinkResult(index, status, reasons, 'box', 0.9, observation, detection_id, (320.0, 240.0, 240.0, 180.0))


# 필드 → 실제 메시지
def message_of(observation, revision=1, result=None, **changes):
    values = dict(robot_id='robot_1', camera='front_rgbd', source=fixture.SOURCE, camera_frame=fixture.FRAME,
                  stamp_ns=observation.stamp_ns if observation is not None else fixture.STAMP, n_detections=2,
                  transform_status='DISABLED')
    values.update(changes)
    fields = sm.surface_fields(result or link_result(observation), **values)

    return sm.to_message(fields, '/ax/robot_1/c2_surface', 'c2s-test', revision)


# 법선·축을 돌리는 강체 변환(optical → base_link 배치의 시험값)
def mount():
    matrix = fixture.np.eye(4)
    matrix[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
    matrix[:3, 3] = [0.73, -0.1, 0.2]

    return matrix


class MessageCase(unittest.TestCase):
    def setUp(self):
        if SurfaceObservation is None:
            self.skipTest('ax_interfaces 없음: 격리 install을 source하고 실행해야 한다')

        self.observation = fixture.estimate(fixture.front_plane())
        self.assertTrue(self.observation.valid)


class FieldMapping(MessageCase):
    def test_valid_observation_round_trip(self):
        message = message_of(self.observation, revision=7)
        meta = message.meta
        self.assertEqual((meta.schema_version, meta.source_id, meta.source_session_id, meta.revision),
                         (1, '/ax/robot_1/c2_surface', 'c2s-test', 7))
        self.assertEqual(meta.header.frame_id, fixture.FRAME)
        self.assertEqual(meta.header.stamp.sec * se.NS_PER_S + meta.header.stamp.nanosec, self.observation.stamp_ns)
        self.assertEqual((meta.valid, meta.validity_reason, message.status), (True, '', 'VALID'))
        self.assertEqual((message.robot_id, message.camera, message.source), ('robot_1', 'front_rgbd', fixture.SOURCE))
        self.assertEqual((message.detection_index, message.detection_id, message.class_id), (0, 'trk-1', 'box'))
        self.assertEqual((message.bbox_center_u, message.bbox_size_v, message.detections_in_array), (320.0, 180.0, 2))
        self.assertEqual(message.observation_id, self.observation.observation_id)
        self.assertEqual(len(message.observed), 1)
        self.assertEqual(message.observed[0].frame_id, fixture.FRAME)
        self.assertEqual(message.observed[0].across.x, self.observation.across[0])
        self.assertEqual(message.plane_rms_m, self.observation.quality['plane_rms_m'])
        self.assertEqual(list(message.roi_used), list(self.observation.quality['roi_used']))
        self.assertEqual((message.transform_status, message.transformed), (SurfaceObservation.TRANSFORM_DISABLED, []))

        # 역변환은 원래 C2 관측과 같다(기하·품질·ID·계보).
        restored, problems = sm.observation_from_message(message, LIMIT)
        self.assertEqual(problems, ())
        self.assertEqual(restored, self.observation)

    def test_message_has_no_registration_or_suction_fields(self):
        names = ' '.join(SurfaceObservation.get_fields_and_field_types())

        for word in ('object_id', 'mass', 'scene_revision', 'suction', 'association', 'confidence'):
            self.assertNotIn(word, names)

    def test_rejected_observation_is_published_with_reasons(self):
        # 뒤쪽 벽과 물체 면이 섞인 ROI(test_c2_surface 복수 평면 거부 장면)
        depth = fixture.draw_rectangle(fixture.blank(), (0.0, 0.0, 1.6), (0, 0, -1), (1, 0, 0), 3.0, 3.0)
        depth = fixture.draw_rectangle(depth, (-0.04, 0.0, 1.0), (0, 0, -1), (1, 0, 0), 0.20, 0.20)
        rejected = fixture.estimate(depth)
        self.assertIn('MULTIPLE_SURFACES', rejected.reasons)
        message = message_of(rejected)
        self.assertEqual((message.meta.valid, message.status, list(message.reasons)),
                         (False, 'REJECTED', list(rejected.reasons)))
        self.assertEqual(message.meta.validity_reason, rejected.reasons[0])
        self.assertEqual((message.observed, message.axis_ambiguous), ([], False))
        # 계산하지 못한 품질은 NaN·-1 표식이고 역변환에서 빠진다.
        self.assertTrue(math.isnan(message.plane_rms_m))
        self.assertEqual(message.surface_point_count, -1)
        restored, problems = sm.observation_from_message(message, LIMIT)
        self.assertEqual(problems, ())
        self.assertEqual((restored.status, restored.reasons), (se.REJECTED, rejected.reasons))
        self.assertEqual(restored.quality, rejected.quality)

        adapted = sm.adapt_message(message, fixture.fixture_inputs(restored), LIMIT)
        self.assertIsNone(adapted.surface)
        self.assertEqual(adapted.reasons[0], 'OBSERVATION_REJECTED')

    def test_detection_without_observation(self):
        message = message_of(None, result=link_result(None))
        self.assertEqual((message.observation_id, message.status, list(message.reasons)),
                         ('', 'REJECTED', ['BBOX_INVALID']))
        self.assertEqual(message.meta.validity_reason, 'BBOX_INVALID')
        self.assertEqual(sm.observation_from_message(message, LIMIT), (None, ('NO_OBSERVATION', 'BBOX_INVALID')))


class StampExactness(MessageCase):
    def test_epoch_nanoseconds_survive_message(self):
        for stamp in (fixture.EPOCH, fixture.EPOCH + 1, fixture.EPOCH + 999):
            observation = fixture.observe_at(stamp)
            message = message_of(observation)
            self.assertEqual(message.stamp_ns, stamp)
            self.assertEqual((message.meta.header.stamp.sec, message.meta.header.stamp.nanosec),
                             divmod(stamp, se.NS_PER_S))
            restored, _ = sm.observation_from_message(message, LIMIT)
            self.assertEqual((restored.stamp_ns, restored.observation_id), (stamp, observation.observation_id))

    def test_header_and_stamp_ns_must_match_exactly(self):
        message = message_of(fixture.observe_at(fixture.EPOCH))
        message.stamp_ns += 1
        self.assertEqual(sm.observation_from_message(message, LIMIT), (None, ('STAMP_MISMATCH',)))
        message.stamp_ns = 0
        message.meta.header.stamp.sec, message.meta.header.stamp.nanosec = 0, 0
        self.assertEqual(sm.observation_from_message(message, LIMIT), (None, ('STAMP_MISMATCH',)))


class Consistency(MessageCase):
    def test_inconsistent_or_unsupported_messages_are_refused(self):
        cases = (
            (lambda m: setattr(m.meta, 'schema_version', 2), 'SCHEMA_VERSION_UNSUPPORTED'),
            (lambda m: setattr(m.meta, 'valid', False), 'MESSAGE_INCONSISTENT'),
            (lambda m: setattr(m, 'observed', []), 'MESSAGE_INCONSISTENT'),
            (lambda m: setattr(m.observed[0], 'frame_id', 'robot_1/other'), 'FRAME_MISMATCH'),
            (lambda m: setattr(m.observed[0].normal, 'x', math.nan), 'GEOMETRY_INVALID'),
            (lambda m: setattr(m, 'observation_id', 'obsL-' + m.observation_id[4:]), 'OBSERVATION_INVALID:'),
            (lambda m: setattr(m, 'robot_id', 'r' * (LIMIT + 1)), 'TEXT_LIMIT'),
        )

        for change, expected in cases:
            with self.subTest(expected=expected):
                message = message_of(self.observation)
                change(message)
                observation, problems = sm.observation_from_message(message, LIMIT)
                self.assertIsNone(observation)
                self.assertTrue(problems[0].startswith(expected), problems)

        with self.assertRaises(ValueError):
            sm.observation_from_message(message_of(self.observation), LIMIT, frame='map')

        with self.assertRaises(ValueError):
            sm.observation_from_message(message_of(self.observation), 0)

        with self.assertRaises(ValueError):
            sm.surface_fields(link_result(self.observation), robot_id='robot_1', camera='c', source='s',
                              camera_frame=fixture.FRAME, stamp_ns=1, n_detections=1, transform_status='DONE')


class TransformedAndC3(MessageCase):
    def setUp(self):
        super().setUp()
        self.moved = se.transform_observation(self.observation, mount(), TARGET, fixture.FRAME, fixture.STAMP)
        self.assertTrue(self.moved.valid)

    def message(self):
        return message_of(self.observation, transform_status='OK', transformed=self.moved,
                          transform_stamp_ns=fixture.STAMP)

    def test_transformed_restores_lineage(self):
        message = self.message()
        self.assertEqual(message.transform_status, SurfaceObservation.TRANSFORM_OK)
        self.assertEqual((message.transform_stamp_ns, message.transformed[0].frame_id), (fixture.STAMP, TARGET))
        restored, problems = sm.observation_from_message(message, LIMIT, frame='transformed')
        self.assertEqual(problems, ())
        self.assertEqual(restored, self.moved)
        self.assertIsNone(se.lineage_problem(restored))

        # 카메라 frame 선택은 원래 관측 그대로다.
        self.assertEqual(sm.observation_from_message(message, LIMIT)[0], self.observation)

    def test_transform_not_ok_or_inconsistent(self):
        disabled = message_of(self.observation)
        self.assertEqual(sm.observation_from_message(disabled, LIMIT, frame='transformed'),
                         (None, ('TRANSFORM_UNAVAILABLE:DISABLED',)))
        failed = message_of(self.observation, transform_status='FAILED', transform_reason='TF_UNAVAILABLE_AT_STAMP')
        self.assertEqual((failed.transform_reason, failed.transform_stamp_ns, failed.transformed),
                         ('TF_UNAVAILABLE_AT_STAMP', 0, []))
        self.assertEqual(sm.observation_from_message(failed, LIMIT, frame='transformed'),
                         (None, ('TRANSFORM_UNAVAILABLE:FAILED',)))
        shifted = self.message()
        shifted.transform_stamp_ns += 1
        self.assertEqual(sm.observation_from_message(shifted, LIMIT, frame='transformed'),
                         (None, ('MESSAGE_INCONSISTENT',)))

    def test_adapter_and_c3_handoff_accept_bound_fixture(self):
        from ax_grasp_planner.c2_handoff import prepare_c2_candidates
        from ax_grasp_planner.planner import Constraints

        message = self.message()
        restored, _ = sm.observation_from_message(message, LIMIT, frame='transformed')
        adapted = sm.adapt_message(message, fixture.fixture_inputs(restored), LIMIT, frame='transformed')
        self.assertEqual(adapted.reasons, ())
        self.assertEqual(adapted.provenance['stamp_ns'], fixture.STAMP)
        self.assertEqual(adapted.surface.frame_id, TARGET)
        result = prepare_c2_candidates(adapted, Constraints(1, 0.17, 0.13, 2.0), fixture.STAMP + 100_000_000,
                                       robot_id='robot_1', reachability=lambda pose: True,
                                       collision=lambda *poses: True)
        self.assertTrue(result.ready, result.reasons)
        self.assertEqual(result.stamp_ns, fixture.STAMP)

        # 대응 판정이 없으면 메시지가 VALID여도 Surface를 만들지 않는다.
        held = sm.adapt_message(message, fixture.fixture_inputs(None), LIMIT, frame='transformed')
        self.assertIsNone(held.surface)
        self.assertIn('TARGET_ASSOCIATION_UNDEFINED', held.reasons)

        # 메시지 변환 문제는 어댑터 전에 사유로 돌려준다.
        broken = self.message()
        broken.stamp_ns += 1
        self.assertEqual(sm.adapt_message(broken, fixture.fixture_inputs(restored), LIMIT).reasons,
                         ('STAMP_MISMATCH',))


class DetectionIdentity(unittest.TestCase):
    def test_detection_id_is_bounded_and_kept(self):
        settings = link.LinkSettings(fixture.FRAME, fixture.SOURCE, 2, 0.5, 0.05, 4, 2, 8)
        hypothesis = SimpleNamespace(hypothesis=SimpleNamespace(class_id='box', score=0.7))
        item = SimpleNamespace(results=[hypothesis], id='x' * 9)
        self.assertEqual(link.size_problem(SimpleNamespace(detections=[item]), settings), 'TEXT_LIMIT')
        item.id = 'trk-7'
        self.assertIsNone(link.size_problem(SimpleNamespace(detections=[item]), settings))


if __name__ == '__main__':
    unittest.main()
