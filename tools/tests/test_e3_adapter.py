"""E3 W6 adapter tests."""

from __future__ import annotations

import sys
from pathlib import Path
from uuid import uuid4

import pytest

ROOT = Path(__file__).parents[2]
sys.path.insert(0, str(ROOT / "src" / "ax_e3"))
sys.path.insert(0, str(ROOT / "src"))

from ax_e3 import AdapterError, AgentAdapter, AgentAction, AgentReasoningState, TrustedIdentity


def make_id(prefix: str) -> str:
    return f"{prefix}-{uuid4()}"


def identity(*, authenticated: bool = True, sender: str = "agent_central", generation: int = 3) -> TrustedIdentity:
    return TrustedIdentity(
        sender_agent_id=sender,
        agent_session_id="session:e3:w6",
        agent_receive_generation=generation,
        authenticated=authenticated,
    )


def proposal(snapshot_id: int) -> dict[str, object]:
    return {
        "proposal_id": make_id("proposal"),
        "action": AgentAction.ASSIGN_TASK.value,
        "snapshot_id": snapshot_id,
        "target_team_id": "team_3",
        "target_robot_id": "robot_1",
        "task_id": "task_1",
        "evidence_ids": ["evidence_1"],
        "explanation": "validated candidate",
    }


def test_authentication_is_fail_closed() -> None:
    with pytest.raises(AdapterError, match="authentication"):
        AgentAdapter(identity(authenticated=False))


def test_proposal_injects_trusted_metadata_and_does_not_execute() -> None:
    adapter = AgentAdapter(identity())
    adapter.begin_reasoning()
    output = adapter.build_proposal(proposal(1), {"snapshot_id": 1, "allowed_robot_ids": ["robot_1"]})

    assert output["sender_agent_id"] == "agent_central"
    assert output["agent_receive_generation"] == 3
    assert output["evidence_ids"] == ["evidence_1"]
    assert adapter.state == AgentReasoningState.ACCEPTED


def test_stale_snapshot_and_scope_are_rejected() -> None:
    adapter = AgentAdapter(identity())
    with pytest.raises(AdapterError, match="stale"):
        adapter.build_proposal(proposal(1), {"snapshot_id": 2})
    with pytest.raises(AdapterError, match="out of scope"):
        adapter.build_proposal(proposal(1), {"snapshot_id": 1, "allowed_robot_ids": ["robot_2"]})
    assert adapter.state == AgentReasoningState.REJECTED


def test_duplicate_json_keys_are_rejected() -> None:
    with pytest.raises(AdapterError, match="duplicate"):
        AgentAdapter.parse_json('{"action":"NO_ACTION","action":"ASSIGN_TASK"}')


def test_e1_plan_draft_is_reused_and_plan_is_contract_shaped() -> None:
    adapter = AgentAdapter(identity())
    snapshot_id = 1
    plan = {
        "plan_id": make_id("plan"),
        "plan_revision": 1,
        "snapshot_id": snapshot_id,
        "decision": "PLAN",
        "team_id": "team_3",
        "task_ids": ["task_1"],
        "steps": [
            {
                "step_key": "wait_1",
                "operation": "WAIT",
                "robot_role": "MANIPULATOR",
                "robot_id": "robot_1",
                "task_id": "task_1",
                "object_id": "object_1",
                "location_id": "WAIT",
                "preconditions": [{"precondition_id": "ready", "condition_owner": "D", "robot_id": "", "predicate": "ready"}],
                "depends_on": [],
                "terminal": True,
                "on_failure": "FAIL_TERMINATE",
            },
        ],
        "explanation": "validated plan",
    }

    output = adapter.build_plan(plan, {"snapshot_id": snapshot_id, "usable": True, "team_id": "team_3", "tasks": {"task_1": {"object_id": "object_1"}}, "locations": {"WAIT": "WAIT"}, "robot_roles": {"robot_1": "MANIPULATOR"}, "predicates": {"D": ["ready"]}})
    assert output["sender_agent_id"] == "agent_central"
    assert output["steps"][0]["operation"] == "WAIT"


def test_non_central_agent_cannot_publish_plan() -> None:
    adapter = AgentAdapter(identity(sender="agent_robot_1"))
    with pytest.raises(AdapterError, match="agent_central"):
        adapter.build_plan({}, {"snapshot_id": 1})
