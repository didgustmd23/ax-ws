"""D4 W5 보류 수명주기·재시도 예산 회귀 테스트."""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "ax_d4"))

from ax_d4.w5_policy import (  # noqa: E402
    ATTEMPT_FINISHED,
    ATTEMPT_UNCERTAIN,
    FAILED_ISOLATED,
    HELD,
    HOLD_PENDING,
    RECHECK,
    RELEASED,
    HoldRecord,
    PolicyError,
    W5PolicyLedger,
)
from ax_d4.common_contract import make_execution_id  # noqa: E402


def make_ledger(tmp_path):
    ledger = W5PolicyLedger(tmp_path / "w5.sqlite3")
    ledger.create_hold(HoldRecord("hold-1", HOLD_PENDING, "EVIDENCE_CONFLICT",
                                 recovery_context_id="recovery-1"))
    ledger.register_budget("budget-1", "recovery-1", "GRASP_ATTEMPT", 2,
                           ["exec-1", "exec-2"], 10.0)
    return ledger


def test_hold_lifecycle_uses_only_contract_transitions(tmp_path):
    ledger = make_ledger(tmp_path)
    with pytest.raises(PolicyError):
        ledger.transition_hold("hold-1", RELEASED, reason_resolved=True,
                               safe_boundary_confirmed=True)
    assert ledger.transition_hold("hold-1", HELD, safe_boundary_confirmed=True).state == HELD
    assert ledger.transition_hold("hold-1", RECHECK).state == RECHECK
    assert ledger.transition_hold("hold-1", HELD, safe_boundary_confirmed=True).state == HELD
    assert ledger.transition_hold("hold-1", RECHECK).state == RECHECK
    assert ledger.transition_hold("hold-1", RELEASED, reason_resolved=True,
                                  safe_boundary_confirmed=True).state == RELEASED
    with pytest.raises(PolicyError):
        ledger.transition_hold("hold-1", HELD, safe_boundary_confirmed=True)


def test_recheck_budget_exhaustion_ends_as_failed_isolated(tmp_path):
    ledger = make_ledger(tmp_path)
    ledger.transition_hold("hold-1", RECHECK)
    assert ledger.transition_hold("hold-1", FAILED_ISOLATED,
                                  recovery_exhausted=True).state == FAILED_ISOLATED


def test_attempt_budget_deduction_and_uncertain_reservation_survive_reopen(tmp_path):
    ledger = make_ledger(tmp_path)
    ledger.start_attempt("budget-1", "exec-1", 0, 100, 0)
    ledger.finish_attempt("exec-1", ATTEMPT_UNCERTAIN, 1.25)
    with pytest.raises(PolicyError):
        ledger.start_attempt("budget-1", "exec-1", 0, 101, 0)
    restored = W5PolicyLedger(tmp_path / "w5.sqlite3")
    view = restored.budget("budget-1")
    assert (view.used_attempts, view.uncertain_attempts, view.elapsed_s) == (1, 1, 1.25)


def test_finished_attempt_consumes_one_slot_and_allow_list_is_enforced(tmp_path):
    ledger = make_ledger(tmp_path)
    ledger.start_attempt("budget-1", "exec-1", 0, 100, 0)
    ledger.finish_attempt("exec-1", ATTEMPT_FINISHED, 2.0)
    with pytest.raises(PolicyError):
        ledger.start_attempt("budget-1", "not-allowed", 1, 101, 0)
    ledger.start_attempt("budget-1", "exec-2", 1, 102, 0)
    with pytest.raises(PolicyError):
        ledger.start_attempt("budget-1", "exec-2", 1, 103, 0)


def test_recheck_to_held_requires_remaining_budget(tmp_path):
    ledger = make_ledger(tmp_path)
    ledger.start_attempt("budget-1", "exec-1", 0, 100, 0)
    ledger.finish_attempt("exec-1", ATTEMPT_FINISHED, 1.0)
    ledger.start_attempt("budget-1", "exec-2", 1, 101, 0)
    ledger.finish_attempt("exec-2", ATTEMPT_FINISHED, 1.0)
    ledger.transition_hold("hold-1", RECHECK)
    with pytest.raises(PolicyError, match="invalid hold transition"):
        ledger.transition_hold("hold-1", HELD, safe_boundary_confirmed=True)


def test_query_budget_reports_and_enforces_frozen_state(tmp_path):
    ledger = make_ledger(tmp_path)
    frozen = ledger.set_budget_frozen("budget-1", True)
    assert frozen.frozen is True
    queried = ledger.budgets_for_context("recovery-1")
    assert queried[0].frozen is True
    with pytest.raises(PolicyError, match="frozen"):
        ledger.start_attempt("budget-1", "exec-1", 0, 100, 0)


def test_execution_ref_must_match_derived_id_and_attempt_index(tmp_path):
    ledger = make_ledger(tmp_path)
    execution_ref = {
        "derive_rule_version": "derive-v1",
        "root_execution_id": "exec-root",
        "step_key": "step-pick",
        "operation": "PICK",
        "attempt_index": 0,
    }
    execution_id = make_execution_id("exec-root", "step-pick", "PICK", 0)
    ledger.register_budget("budget-2", "recovery-1", "GRASP_ATTEMPT", 1,
                           [execution_id], 10.0)
    ledger.start_attempt("budget-2", execution_id, 0, 100, 0,
                         execution_ref=execution_ref)
    with pytest.raises(PolicyError, match="attempt_index"):
        ledger.start_attempt("budget-1", "exec-2", 1, 101, 0,
                             execution_ref={**execution_ref, "attempt_index": 0})
