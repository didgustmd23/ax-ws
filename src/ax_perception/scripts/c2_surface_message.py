#!/usr/bin/env python3
"""C2 표면 관측 ↔ ax_interfaces/SurfaceObservation 메시지 변환(#123).

발행 쪽
  - surface_fields(): 검출 연결 결과(LinkResult)·관측·TF 결과 → 메시지 필드 사전(순수 함수, ROS 불필요).
  - to_message(): 필드 사전 → SurfaceObservation 메시지(ax_interfaces 필요, 함수 안에서 import).
받는 쪽(C3·C4가 호출만 하면 되게 C2가 소유)
  - observation_from_message(): 메시지 → surface_estimation.SurfaceObservation(어댑터 입력 관측). duck typing.
  - adapt_message(): 위 + c2_surface_adapter.to_surface → AdapterResult. 이후 C3 publish_c2_result에 넘긴다.

경계: 메시지는 관측된 윗면 사실(평면 적합 범위)만 담는다. object_id·질량·scene_revision·흡착 적합·대응 판정은
없으며 C3·C4가 AdapterInputs로 붙인다. 메시지 VALID는 plane_fit 유효일 뿐 물체 동일성이 아니다.
시각: 권위 값은 정수 stamp_ns다. header stamp(sec·nanosec 정수)와 정확히 같아야 하며 float 초로 비교하지 않는다.
제한: adapt_message는 c2_surface_adapter가 C3 소스 경로를 import하므로 저장소 소스 경로에서만 동작한다(설치 미지원).
"""

from dataclasses import replace
import math

import surface_estimation as se

SCHEMA_VERSION = 1
# TF 변환 상태 이름 → 메시지 상수 값(SurfaceObservation.msg TRANSFORM_*)
TRANSFORM_CODES = {'DISABLED': 0, 'NOT_ATTEMPTED': 1, 'OK': 2, 'FAILED': 3, 'REJECTED': 4}
TRANSFORM_NAMES = {code: name for name, code in TRANSFORM_CODES.items()}
# 품질 지표: 실수(미계산 NaN)와 개수(미계산 -1)
QUALITY_FLOATS = ('valid_fraction', 'inlier_fraction', 'second_plane_fraction', 'component_fraction',
                  'plane_rms_m', 'plane_p95_m', 'incidence_deg')
QUALITY_INTS = ('roi_pixel_count', 'valid_point_count', 'surface_point_count')
FRAMES = ('observed', 'transformed')


# 관측 기하 → SurfaceGeometry 필드 사전(VALID 관측만)
def geometry_fields(observation):
    return {'frame_id': observation.frame_id, 'center': tuple(observation.center),
            'normal': tuple(observation.normal), 'tangent': tuple(observation.tangent),
            'across': tuple(observation.across), 'width_m': float(observation.width_m),
            'depth_m': float(observation.depth_m)}


# 관측 품질 사전 → 고정 필드(미계산 값은 NaN·-1·빈 목록)
def quality_fields(quality):
    fields = {}

    for key in QUALITY_FLOATS:
        value = quality.get(key)
        fields[key] = float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else math.nan

    for key in QUALITY_INTS:
        value = quality.get(key)
        fields[key] = int(value) if se.is_integer(value) and value >= 0 else -1

    roi = quality.get('roi_used')
    fields['roi_used'] = [int(value) for value in roi] if isinstance(roi, (list, tuple)) and len(roi) == 4 else []
    fields['edge_clipped'] = bool(quality.get('edge_clipped', False))

    return fields


# 검출 연결 결과 1개 → 메시지 필드 사전.
# transform_status: TRANSFORM_CODES 이름. transformed: OK일 때 변환 관측(VALID). 그 외 None.
def surface_fields(result, *, robot_id, camera, source, camera_frame, stamp_ns, n_detections,
                   transform_status, transform_reason='', transformed=None, transform_stamp_ns=0):
    if transform_status not in TRANSFORM_CODES:
        raise ValueError('TRANSFORM_STATUS_UNKNOWN: ' + str(transform_status))

    observation = result.observation
    valid = observation is not None and observation.valid
    reasons = [str(reason) for reason in result.reasons]
    bbox = result.bbox if result.bbox is not None else (math.nan,) * 4
    ok = transform_status == 'OK' and transformed is not None and transformed.valid

    fields = {
        'stamp_ns': int(stamp_ns), 'camera_frame': camera_frame, 'robot_id': robot_id, 'camera': camera,
        'source': source, 'valid': valid, 'validity_reason': '' if valid else (reasons[0] if reasons else 'REJECTED'),
        'observation_id': observation.observation_id if observation is not None else '',
        'validity_scope': observation.validity_scope if observation is not None else se.VALIDITY_SCOPE,
        'normal_convention': observation.normal_convention if observation is not None else se.NORMAL_CONVENTION,
        'roi_origin': observation.roi_origin if observation is not None else '',
        'status': observation.status if observation is not None else se.REJECTED,
        'reasons': reasons,
        'detection_index': int(result.detection_index), 'detection_id': result.detection_id or '',
        'class_id': result.class_id or '', 'score': float(result.score),
        'bbox': tuple(float(value) for value in bbox), 'detections_in_array': int(n_detections),
        'observed': [geometry_fields(observation)] if valid else [],
        'axis_ambiguous': bool(observation.axis_ambiguous) if valid else False,
        'transform_status': transform_status, 'transform_reason': transform_reason or '',
        'transform_stamp_ns': int(transform_stamp_ns) if ok else 0,
        'transformed': [geometry_fields(transformed)] if ok else [],
    }
    fields.update(quality_fields(observation.quality if observation is not None else {}))

    return fields


# 필드 사전 → ax_interfaces/SurfaceObservation 메시지(source_id·세션·revision은 발행 노드가 준다)
def to_message(fields, source_id, session_id, revision):
    from geometry_msgs.msg import Point, Vector3
    from ax_interfaces.msg import SurfaceGeometry, SurfaceObservation

    # 3튜플 → Vector3
    def vector(values):
        return Vector3(x=values[0], y=values[1], z=values[2])

    # 기하 사전 → SurfaceGeometry
    def geometry(item):
        center = Point(x=item['center'][0], y=item['center'][1], z=item['center'][2])

        return SurfaceGeometry(frame_id=item['frame_id'], center=center, normal=vector(item['normal']),
                               tangent=vector(item['tangent']), across=vector(item['across']),
                               width_m=item['width_m'], depth_m=item['depth_m'])

    message = SurfaceObservation()
    meta = message.meta
    # header stamp는 정수 stamp_ns에서 정수로 나눠 만든다(float 경유 없음).
    meta.header.stamp.sec, meta.header.stamp.nanosec = divmod(fields['stamp_ns'], se.NS_PER_S)
    meta.header.frame_id = fields['camera_frame']
    meta.schema_version = SCHEMA_VERSION
    meta.source_id = source_id
    meta.source_session_id = session_id
    meta.revision = revision
    meta.valid = fields['valid']
    meta.validity_reason = fields['validity_reason']

    for key in ('stamp_ns', 'robot_id', 'camera', 'source', 'observation_id', 'validity_scope', 'normal_convention',
                'roi_origin', 'status', 'reasons', 'detection_index', 'detection_id', 'class_id', 'score',
                'detections_in_array', 'axis_ambiguous', 'transform_reason', 'transform_stamp_ns', 'edge_clipped',
                'roi_used') + QUALITY_FLOATS + QUALITY_INTS:
        setattr(message, key, fields[key])

    message.bbox_center_u, message.bbox_center_v, message.bbox_size_u, message.bbox_size_v = fields['bbox']
    message.observed = [geometry(item) for item in fields['observed']]
    message.transform_status = TRANSFORM_CODES[fields['transform_status']]
    message.transformed = [geometry(item) for item in fields['transformed']]

    return message


# 메시지 벡터·점 → 유한 3튜플(아니면 None)
def triple(value):
    items = (value.x, value.y, value.z)

    return tuple(float(item) for item in items) if all(math.isfinite(item) for item in items) else None


# SurfaceGeometry 메시지 → 기하 사전(비유한 값이 있으면 None)
def geometry_values(item):
    vectors = {name: triple(getattr(item, name)) for name in ('center', 'normal', 'tangent', 'across')}

    if any(value is None for value in vectors.values()):
        return None

    if not (math.isfinite(item.width_m) and math.isfinite(item.depth_m)):
        return None

    return dict(vectors, width_m=float(item.width_m), depth_m=float(item.depth_m))


# 메시지 품질 필드 → 관측 quality 사전(미계산 표식 NaN·-1·빈 목록은 키를 뺀다)
def quality_values(message):
    quality = {}

    for key in QUALITY_FLOATS:
        value = getattr(message, key)

        if math.isfinite(value):
            quality[key] = float(value)

    for key in QUALITY_INTS:
        value = getattr(message, key)

        if value >= 0:
            quality[key] = int(value)

    if len(message.roi_used) == 4:
        quality['roi_used'] = [int(value) for value in message.roi_used]
        quality['edge_clipped'] = bool(message.edge_clipped)

    return quality


# 메시지 → (se.SurfaceObservation 또는 None, 문제 사유 튜플).
# frame='observed'면 처음 관측 카메라 frame, 'transformed'면 C2 TF 변환본(계보 포함).
# max_text_len: 받는 문자열 길이 상한(문자 수, 호출자 명시). 거절 관측은 REJECTED 관측으로 돌려준다(어댑터가 보류).
def observation_from_message(message, max_text_len, frame='observed'):
    if frame not in FRAMES:
        raise ValueError('FRAME_CHOICE_INVALID: ' + str(frame))

    if not se.is_integer(max_text_len) or max_text_len < 1:
        raise ValueError('MAX_TEXT_LEN_INVALID')

    meta = message.meta

    if meta.schema_version != SCHEMA_VERSION:
        return None, ('SCHEMA_VERSION_UNSUPPORTED',)

    texts = [message.robot_id, message.camera, message.source, message.observation_id, message.validity_scope,
             message.normal_convention, message.roi_origin, message.status, meta.header.frame_id,
             message.detection_id, message.class_id, message.transform_reason] + list(message.reasons)
    texts += [item.frame_id for item in list(message.observed) + list(message.transformed)]

    if not all(isinstance(text, str) and len(text) <= max_text_len for text in texts):
        return None, ('TEXT_LIMIT',)

    try:
        header_ns = se.stamp_ns_from_header(meta.header.stamp.sec, meta.header.stamp.nanosec)
    except ValueError:
        return None, ('STAMP_INVALID',)

    # 권위 시각은 정수 stamp_ns. header와 1 ns라도 다르면 받지 않는다.
    if message.stamp_ns <= 0 or header_ns != message.stamp_ns:
        return None, ('STAMP_MISMATCH',)

    if not message.observation_id:
        return None, ('NO_OBSERVATION',) + tuple(message.reasons)

    valid = message.status == se.VALID
    observed_frame = meta.header.frame_id

    # meta.valid·status·기하 개수가 서로 맞아야 한다.
    if meta.valid != valid or len(message.observed) != (1 if valid else 0) or not observed_frame:
        return None, ('MESSAGE_INCONSISTENT',)

    geometry = {}

    if valid:
        item = message.observed[0]
        geometry = geometry_values(item)

        if geometry is None:
            return None, ('GEOMETRY_INVALID',)

        if item.frame_id != observed_frame:
            return None, ('FRAME_MISMATCH',)

    try:
        observation = se.SurfaceObservation(
            message.status, tuple(message.reasons), message.observation_id, message.robot_id, observed_frame,
            int(message.stamp_ns), se.HEADER, message.roi_origin, normal_convention=message.normal_convention,
            axis_ambiguous=bool(message.axis_ambiguous) if valid else None, quality=quality_values(message),
            observed_frame_id=observed_frame, validity_scope=message.validity_scope, **geometry)
    except ValueError as error:
        return None, ('OBSERVATION_INVALID:' + str(error).split(':', 1)[0],)

    if frame == 'observed' or not valid:
        return observation, ()

    status = TRANSFORM_NAMES.get(message.transform_status, 'UNKNOWN')

    if status != 'OK':
        return None, ('TRANSFORM_UNAVAILABLE:' + status,)

    if len(message.transformed) != 1 or message.transform_stamp_ns != message.stamp_ns:
        return None, ('MESSAGE_INCONSISTENT',)

    item = message.transformed[0]
    moved = geometry_values(item)

    if moved is None or not item.frame_id or item.frame_id == observed_frame:
        return None, ('GEOMETRY_INVALID',)

    # C2 노드의 transform_observation과 같은 계보(처음 frame → target, 관측 stamp_ns)로 복원한다.
    return replace(observation, frame_id=item.frame_id,
                   transforms=((observed_frame, item.frame_id, int(message.stamp_ns)),), **moved), ()


# 메시지 → C3 Surface 어댑터 결과. inputs는 c2_surface_adapter.AdapterInputs(C3·C4가 붙이는 외부 값).
# 메시지 변환 문제면 surface None·사유를 돌려준다(가짜 Surface를 만들지 않음).
def adapt_message(message, inputs, max_text_len, frame='observed'):
    import c2_surface_adapter as adapter

    observation, problems = observation_from_message(message, max_text_len, frame)

    if observation is None:
        return adapter.AdapterResult(None, tuple(problems), {})

    return adapter.to_surface(observation, inputs, max_text_len)
