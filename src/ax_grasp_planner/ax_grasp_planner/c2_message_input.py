"""C2 공식 표면 메시지를 작업 문맥·검증기와 결합하는 C3 수신 경계입니다."""

from dataclasses import dataclass
import threading

from ax_grasp_planner.c2_handoff import C2HandoffResult, prepare_c2_candidates


@dataclass(frozen=True)
class C2MessageContext:
    """내부 연결부가 제공할 실제 작업 근거입니다. 관측 메시지로 추정하지 않습니다."""

    inputs: object
    constraints: object
    reachability: object = None
    collision: object = None
    max_text_len: int = 512
    frame: str = 'transformed'
    draft: bool = False


class C2MessageInput:
    """미연결·미확인 관측은 보류하고 C2가 소유한 변환 함수만 호출합니다."""

    def __init__(self, robot_id):
        """관측 순서 이력은 로봇별 수신 경계 안에서 제한된 크기로 관리합니다."""
        self.robot_id = robot_id
        self.lock = threading.RLock()
        self.provider = self.adapter = None
        self.defer_unmatched = False
        self.ranker = None
        self.sources = {}
        self.retired = {}
        self.last_error = None

    def configure(self, provider, adapter, *, defer_unmatched=False):
        """현재 관측에 대한 작업 근거 제공자와 C2 adapt_message를 명시적으로 연결합니다."""
        if not callable(provider) or not callable(adapter):
            raise ValueError('context provider and C2 message adapter must be callable')
        with self.lock:
            self.provider, self.adapter = provider, adapter
            self.defer_unmatched = defer_unmatched

    def handle(self, message, now_ns):
        """정수 시각·출처·순서를 검사하고 기존 C2→C3 판정 경로로 전달합니다."""
        with self.lock:
            self.last_error = None
            try:
                return self._handle(message, now_ns)
            except Exception as error:
                # 외부 문맥/어댑터의 예외가 ROS spin을 종료하거나 성공 후보를 만들지 않게 한다.
                self.last_error = repr(error)
                return self._pending(message, 'C2_INPUT_FAILED')

    def _pending(self, message, reason):
        """사유는 C3 내부 진단이며 임의의 D-13 코드나 가짜 Surface를 만들지 않습니다."""
        return C2HandoffResult(None, (reason,), getattr(message, 'stamp_ns', 0), {})

    def _handle(self, message, now_ns):
        """C2 EVENT 재수신으로 후보 수명이나 게시 순서를 갱신하지 않습니다."""
        meta = message.meta
        if message.robot_id != self.robot_id:
            return self._pending(message, 'C2_ROBOT_MISMATCH')
        if (
            meta.schema_version != 1
            or meta.revision <= 0
            or any(
                not isinstance(value, str) or not value.strip() or len(value) > 512
                for value in (meta.source_id, meta.source_session_id, message.camera)
            )
        ):
            return self._pending(message, 'C2_META_INVALID')
        # epoch 초의 float 비교에서 사라지는 1ns 차이도 원본 정수 시각으로 거절한다.
        stamp = message.stamp_ns
        header = meta.header.stamp.sec * 1_000_000_000 + meta.header.stamp.nanosec
        if (
            type(now_ns) is not int
            or type(stamp) is not int
            or not 0 < stamp <= now_ns
            or stamp != header
        ):
            return self._pending(message, 'C2_STAMP_INVALID')
        key = (meta.source_id, message.camera)
        previous = self.sources.get(key)
        retired = self.retired.get(key, set())
        if meta.source_session_id in retired:
            return self._pending(message, 'C2_RETIRED_SESSION')
        if previous and previous[0] == meta.source_session_id:
            if meta.revision <= previous[1] or stamp < previous[2]:
                return self._pending(message, 'C2_EVENT_OUT_OF_ORDER')
        elif previous:
            if len(retired) >= 64:
                return self._pending(message, 'C2_SESSION_LIMIT')
        elif len(self.sources) >= 16:
            return self._pending(message, 'C2_SOURCE_LIMIT')
        if not self.defer_unmatched:
            self._remember(key, previous, meta, stamp)
        if self.provider is None or self.adapter is None:
            return self._pending(message, 'C2_CONTEXT_UNAVAILABLE')
        context = self.provider(message)
        if context is None:
            return self._pending(message, 'C2_CONTEXT_UNAVAILABLE')
        if not isinstance(context, C2MessageContext):
            return self._pending(message, 'C2_CONTEXT_INVALID')
        if self.defer_unmatched and not context.draft:
            self._remember(key, previous, meta, stamp)
        # 물체 ID·질량·대응 MATCH를 C2 평면으로 만들지 않는다. 상대 소유 어댑터가 검증한다.
        adapted = self.adapter(message, context.inputs, context.max_text_len, frame=context.frame)
        return prepare_c2_candidates(
            adapted,
            context.constraints,
            now_ns,
            robot_id=self.robot_id,
            reachability=context.reachability,
            collision=context.collision,
            draft=context.draft,
            ranker=self.ranker,
        )

    def _remember(self, key, previous, meta, stamp):
        if previous and previous[0] != meta.source_session_id:
            self.retired.setdefault(key, set()).add(previous[0])
        self.sources[key] = (meta.source_session_id, meta.revision, stamp)
