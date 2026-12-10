# ax_e3

E3 W6의 독립 구현 범위인 추론 출력 어댑터를 제공한다.

- E1 planning validator를 재사용해 AgentPlan 초안을 검증한다.
- 신뢰된 sender/session/generation 메타데이터는 외부 인증 경로에서 주입한다.
- 인증되지 않은 입력은 fail-closed로 거부한다.
- 결과는 AgentProposal 또는 AgentPlan 데이터로만 반환하며 직접 작동하지 않는다.

SROS2 자격증명 배포, 실제 LLM 전송, D4 수신 노드 연결은 팀 공통 선행 작업으로 별도 통합해야 한다.
