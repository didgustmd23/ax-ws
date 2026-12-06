# E1 W6 중앙 계획 초안

[프롬프트](PROMPT.md)와 [JSON 스키마](plan_draft.schema.json)는 중앙 Agent의 개발용 출력 계약이다.
D의 스냅샷에서 계획을 만들거나 `NO_ACTION`을 반환한다. 스키마의 PLAN 단계는
`AgentPlan`·`PlanStep`·`PlanCondition` 필드와 D-11 작업 종류를 따른다.

`planning.validate_draft(draft, context)`는 Python `jsonschema`를 사용한다. 스냅샷 어댑터가
`snapshot_id`, `usable`, `team_id`, `tasks`(작업 ID별 `object_id`), `locations`(지점 ID별 용도),
`robot_roles`(로봇 ID별 역할), `predicates`(소유 영역별 등록 판정식)를 공급한다.
만료·누락 등으로 계획을 뒷받침할 수 없으면 `usable=False`로 전달한다.

검사기는 참조·의존 관계·실패 분기·종료점과 조건 대상의 일관성을 확인한다. E3 연결 시에는
어댑터가 발신 ID·세션·수신 세대·계획 ID와 revision을 채우고, D4가 권한·판정 근거·실행 가능성을
독립적으로 검증한다. 이 W6 초안은 오프라인 검사까지 포함한다. 실제 추론·게시·실행 연결은 후속 범위다.

## 프롬프트 평가 사례

| 스냅샷 조건 | 기대 제안 |
|---|---|
| 정상 통로 연속 차단 29초, 예비 통로 가용 | 등록 지점에서 대기 |
| 정상 통로 연속 차단 30초, 같은 방향 예비 통로 가용, 안전·잔량 조건 충족 | 우회 |
| 정상 통로 연속 차단 30초, 예비 통로 상태 불명 | 대기 유지 |
| 적재 전 저잔량, 등록 충전 지점 도달 가능 | 충전 우선 |
| 운반 중 저잔량, 하역 및 충전 지점 도달 가능 | 하역 직후 충전소 이동. 이동 단계에 하역 완료 선행 관계 포함 |
| 운반 중 저잔량, 우회 필요, 하역과 충전 지점 도달 가능 여부 불명 | 근거를 적어 `NO_ACTION` |

오프라인 시험은 위 기대 출력의 형식과 참조를 검사한다. 차단 시간·잔량에 따른 선택과
하역 뒤 충전 순서 준수 자체는 모델 응답 평가 항목이다.

```bash
python3 -m unittest discover -s tools/tests -p test_w6_jongsu.py
```
