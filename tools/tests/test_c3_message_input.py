"""원본 C2 메시지 변환과 C3 수신·후보 판정을 합성 작업 근거로 검증합니다."""

from copy import deepcopy
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).resolve().parents[2]
for relative in ('src/ax_grasp_planner', 'src/ax_perception/scripts', 'tools/tests'):
    sys.path.insert(0, str(ROOT / relative))
import c2_surface_message as sm
import test_c2_surface as fixture
from test_c2_surface_message import message_of
from ax_grasp_planner.c2_message_input import C2MessageContext, C2MessageInput
from ax_grasp_planner.planner import Constraints
from ax_grasp_planner.publisher import CandidatePublisher


@pytest.fixture
def connection():
    # 물체 대응·질량·도달/충돌 판정은 시험용이다. 실제 외부 판정기 구현으로 주장하지 않는다.
    observed = fixture.estimate(fixture.front_plane())
    transformed = fixture.se.transform_observation(
        observed, fixture.np.eye(4), 'robot_1/base_link', fixture.FRAME, fixture.STAMP)
    message = message_of(observed, transform_status='OK', transformed=transformed,
                         transform_stamp_ns=fixture.STAMP)
    context = C2MessageContext(fixture.fixture_inputs(transformed),
                               Constraints(1, 0.17, 0.13, 2.0),
                               reachability=lambda pose: True, collision=lambda *poses: True)
    router = C2MessageInput('robot_1')
    router.configure(lambda message: context, sm.adapt_message)
    return router, message, context


def now(message):
    return message.stamp_ns + 100_000_000


def test_real_c2_conversion_preserves_original_stamp_and_registered_object(connection):
    router, message, _ = connection
    result = router.handle(message, now(message))
    assert result.ready, result.reasons
    assert result.stamp_ns == message.stamp_ns
    assert result.plan.object_id == 'obj-test-0001'
    assert result.plan.frame_id == 'robot_1/base_link'


def test_observation_without_context_cannot_create_candidates(connection):
    _, message, _ = connection
    assert C2MessageInput('robot_1').handle(message, now(message)).reasons == (
        'C2_CONTEXT_UNAVAILABLE',)


@pytest.mark.parametrize('fault,reason', [
    ('robot', 'C2_ROBOT_MISMATCH'), ('schema', 'C2_META_INVALID'),
    ('source', 'C2_META_INVALID'), ('stamp', 'C2_STAMP_INVALID')])
def test_malformed_or_wrong_robot_message_is_rejected(connection, fault, reason):
    router, message, _ = connection
    if fault == 'robot':
        message.robot_id = 'robot_2'
    elif fault == 'schema':
        message.meta.schema_version = 0
    elif fault == 'source':
        message.meta.source_session_id = ''
    else:
        message.stamp_ns += 1
    assert router.handle(message, now(message)).reasons == (reason,)


def test_duplicate_event_does_not_refresh_candidate(connection):
    router, message, _ = connection
    assert router.handle(message, now(message)).ready
    assert router.handle(message, now(message)).reasons == ('C2_EVENT_OUT_OF_ORDER',)


def test_new_session_cannot_be_replaced_by_retired_one(connection):
    router, message, _ = connection
    assert router.handle(message, now(message)).ready
    restarted = deepcopy(message)
    restarted.meta.source_session_id = 'new-c2-session'
    assert router.handle(restarted, now(restarted)).ready
    assert router.handle(message, now(message)).reasons == ('C2_RETIRED_SESSION',)


def test_future_or_expired_observation_is_not_restamped(connection):
    router, message, _ = connection
    assert router.handle(message, message.stamp_ns - 1).reasons == ('C2_STAMP_INVALID',)
    assert router.handle(message, message.stamp_ns + 1_000_000_001).reasons == (
        'OBSERVATION_STALE_OR_INVALID',)


def test_real_association_and_validators_remain_required(connection):
    router, message, context = connection
    router.configure(lambda message: replace(context, reachability=None), sm.adapt_message)
    assert router.handle(message, now(message)).reasons == ('VALIDATORS_UNAVAILABLE',)
    router = C2MessageInput('robot_1')
    context = replace(context, inputs=replace(context.inputs, target_association=None))
    router.configure(lambda message: context, sm.adapt_message)
    assert 'TARGET_ASSOCIATION_UNDEFINED' in router.handle(message, now(message)).reasons


def test_adapter_exception_is_held_not_propagated(connection):
    router, message, context = connection
    router.configure(lambda message: context, Mock(side_effect=RuntimeError('injected failure')))
    assert router.handle(message, now(message)).reasons == ('C2_INPUT_FAILED',)
    assert 'injected failure' in router.last_error


def test_actual_publisher_callback_uses_existing_plan_path(connection):
    router, message, _ = connection
    node = SimpleNamespace(c2_input=router, last_c2_result=None, publish_plan=Mock(),
                           surface_evidence_enabled=False, draft_dir=None,
                           get_clock=lambda: SimpleNamespace(
                               now=lambda: SimpleNamespace(nanoseconds=now(message))),
                           get_logger=Mock())
    node._accept_c2_surface = CandidatePublisher._accept_c2_surface.__get__(node)
    CandidatePublisher.on_c2_surface(node, message)
    assert node.last_c2_result.ready
    node.publish_plan.assert_called_once_with(node.last_c2_result.plan)
    # 정적 검증을 통과해도 게시가 실패하면 진단을 성공으로 남기지 않는다.
    message.meta.revision += 1
    node.publish_plan.side_effect = RuntimeError('publish failed')
    CandidatePublisher.on_c2_surface(node, message)
    assert node.last_c2_result.reasons == ('C3_CANDIDATE_REJECTED',)


def test_source_history_is_bounded(connection):
    router, message, _ = connection
    for number in range(16):
        message.meta.source_id = f'c2-camera-{number}'
        assert router.handle(message, now(message)).ready
    message.meta.source_id = 'c2-over-limit'
    assert router.handle(message, now(message)).reasons == ('C2_SOURCE_LIMIT',)
