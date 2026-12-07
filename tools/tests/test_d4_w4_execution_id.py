"""W4 D4 execution-id and restart-safe duplicate regression tests."""

import importlib
import sqlite3
import sys
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "ax_d4" / "ax_d4"))
sys.path.insert(0, str(ROOT / "src" / "ax_fleet_manager"))
sys.path.insert(0, str(ROOT / "tools" / "tests"))

import common_contract  # noqa: E402
import ledger  # noqa: E402
from ax_fleet_manager.execution_ids import make_execution_id as d2_make_execution_id  # noqa: E402
from test_d4_w0 import make_status  # noqa: E402


def _history_count(database):
    with sqlite3.connect(database) as connection:
        return connection.execute("SELECT COUNT(*) FROM history").fetchone()[0]


def test_duplicate_replay_after_ledger_reopen_does_not_create_history_row(tmp_path):
    database = tmp_path / "restart.sqlite3"
    status = make_status(session="restart-session")

    assert ledger.accept_status(
        status, database, now_sim_s=100, received_boottime_s=100
    ).startswith("새 상태")

    # Reloading the D4 ledger module models a process restart while preserving
    # the same durable SQLite database and source session.
    restarted_ledger = importlib.reload(ledger)
    assert restarted_ledger.accept_status(
        status, database, now_sim_s=100, received_boottime_s=101
    ).startswith("중복 수신")
    assert _history_count(database) == 1


@pytest.mark.parametrize(
    ("root", "step", "operation", "attempt"),
    [
        ("root-001", "load_pick_and_stow", "PICK_AND_STOW", 0),
        ("root-002", "handoff", "TRANSFER", 1),
        ("root-003", "release", "PLACE", 2),
    ],
)
def test_d2_execution_id_vectors_match_d4_contract(root, step, operation, attempt):
    assert common_contract.make_execution_id(root, step, operation, attempt) == d2_make_execution_id(
        root, step, operation, attempt
    )
