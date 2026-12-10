
"""D4 W6 대기 관계 영속화·순환 감지 회귀 시험."""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "ax_d4"))

from ax_d4.w6_deadlock import DeadlockLedger, DeadlockLedgerError  # noqa: E402


def test_wait_relations_restore_and_detect_cycle(tmp_path):
    ledger = DeadlockLedger(tmp_path / "d4.sqlite3")
    ledger.record_wait("robot_1", "robot_2", 10.0)
    ledger.record_wait("robot_2", "robot_1", 11.0, 11.5)

    restored = DeadlockLedger(tmp_path / "d4.sqlite3")
    assert restored.relations()[0].waiter_id == "robot_1"
    assert restored.cycles() == (("robot_1", "robot_2"),)


def test_chain_without_cycle_is_not_deadlock(tmp_path):
    ledger = DeadlockLedger(tmp_path / "d4.sqlite3")
    ledger.record_wait("task_a", "robot_1", 1.0)
    ledger.record_wait("robot_1", "corridor_1", 2.0)
    assert ledger.cycles() == ()
    assert not ledger.has_deadlock()


def test_clear_wait_removes_cycle_edge(tmp_path):
    ledger = DeadlockLedger(tmp_path / "d4.sqlite3")
    ledger.record_wait("a", "b", 1.0)
    ledger.record_wait("b", "a", 2.0)
    ledger.clear_wait("b")
    assert ledger.cycles() == ()


def test_replacing_observed_waits_preserves_unchanged_edges_and_clears_missing_ones(tmp_path):
    ledger = DeadlockLedger(tmp_path / "d4.sqlite3")
    ledger.replace_snapshot({"robot_1": "robot_2", "robot_2": "robot_1"}, 10.0)
    assert ledger.cycles() == (("robot_1", "robot_2"),)
    ledger.replace_snapshot({"robot_1": "robot_2"}, 11.0)
    assert [(edge.waiter_id, edge.started_boottime) for edge in ledger.relations()] == [("robot_1", 10.0)]
    assert ledger.cycles() == ()
    ledger.replace_snapshot({}, 12.0)
    assert ledger.relations() == ()


def test_invalid_time_or_identifier_is_rejected(tmp_path):
    ledger = DeadlockLedger(tmp_path / "d4.sqlite3")
    with pytest.raises(DeadlockLedgerError):
        ledger.record_wait("", "b", 1.0)
    with pytest.raises(DeadlockLedgerError):
        ledger.record_wait("a", "b", 2.0, 1.0)


