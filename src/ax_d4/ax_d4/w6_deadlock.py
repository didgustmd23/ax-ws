"""W6 D4의 대기 관계 영속화와 순환 교착 감지.

이 모듈은 ROS 메시지나 새로운 상태값을 만들지 않고, D4 내부 원장이
관찰한 ``대기자 -> 대기 대상`` 관계만 보존한다. 실제 복구·재계획은
상위 D4 계획 검증기가 계약에 따라 결정해야 하므로 이 모듈은 감지 결과만
반환한다.
"""

from __future__ import annotations

from contextlib import closing
import math
import sqlite3
from dataclasses import dataclass
from pathlib import Path


class DeadlockLedgerError(ValueError):
    """대기 관계의 형식이 계약상 안전하게 해석될 수 없을 때 발생한다."""


@dataclass(frozen=True)
class WaitRelation:
    """현재 원장이 알고 있는 한 개의 대기 관계.

    ``waiter_id``와 ``target_id``는 로봇·하위 작업·자원 등 D4가 이미
    등록한 식별자를 그대로 받는다. 이 계층에서는 식별자의 종류를
    추측하거나 새 ID를 발급하지 않는다.
    """

    waiter_id: str
    target_id: str
    started_boottime: float
    last_progress_boottime: float


class DeadlockLedger:
    """대기 관계를 SQLite에 저장하고 순환 대기만 판정한다.

    설계 계약은 D가 대기 대상과 시작 시각을 원장에 남기고 관계의
    순환을 교착으로 판정하도록 한다. 따라서 이 클래스는 프로세스가
    재시작되어도 현재 대기 관계를 복원하며, 순환이 없는 경우에는
    임의로 교착으로 승격하지 않는다.
    """

    def __init__(self, database_path: str | Path):
        self.database_path = Path(database_path)
        self.database_path.parent.mkdir(parents=True, exist_ok=True)
        self._initialize()

    def _connect(self) -> sqlite3.Connection:
        connection = sqlite3.connect(self.database_path)
        connection.row_factory = sqlite3.Row
        return connection

    def _initialize(self) -> None:
        with self._connect() as connection:
            connection.execute(
                """
                CREATE TABLE IF NOT EXISTS wait_relations (
                    waiter_id TEXT PRIMARY KEY,
                    target_id TEXT NOT NULL,
                    started_boottime REAL NOT NULL,
                    last_progress_boottime REAL NOT NULL
                )
                """
            )

    @staticmethod
    def _validate_id(value: str, field: str) -> str:
        if not isinstance(value, str) or not value.strip():
            raise DeadlockLedgerError(f"{field} must be a non-empty identifier")
        return value

    @staticmethod
    def _validate_time(value: float, field: str) -> float:
        value = float(value)
        if not math.isfinite(value) or value < 0.0:
            raise DeadlockLedgerError(f"{field} must be a finite non-negative time")
        return value

    def record_wait(
        self,
        waiter_id: str,
        target_id: str,
        started_boottime: float,
        last_progress_boottime: float | None = None,
    ) -> WaitRelation:
        """대기 관계를 기록하거나 같은 대기자의 최신 대상·시각으로 갱신한다.

        대기 시간이 얼마나 길어야 하는지는 이 함수에서 정하지 않는다.
        설계의 교착 규칙은 별도의 단계 전이 시간 기준을 요구하지만 그
        운영값은 아직 확정되지 않았으므로, 여기서는 순환 관계 판정에
        필요한 원시 사실만 저장한다.
        """

        waiter_id = self._validate_id(waiter_id, "waiter_id")
        target_id = self._validate_id(target_id, "target_id")
        started = self._validate_time(started_boottime, "started_boottime")
        progress = started if last_progress_boottime is None else self._validate_time(
            last_progress_boottime, "last_progress_boottime"
        )
        if progress < started:
            raise DeadlockLedgerError("last_progress_boottime cannot precede start")

        relation = WaitRelation(waiter_id, target_id, started, progress)
        with self._connect() as connection:
            connection.execute(
                """
                INSERT INTO wait_relations
                    (waiter_id, target_id, started_boottime, last_progress_boottime)
                VALUES (?, ?, ?, ?)
                ON CONFLICT(waiter_id) DO UPDATE SET
                    target_id=excluded.target_id,
                    started_boottime=excluded.started_boottime,
                    last_progress_boottime=excluded.last_progress_boottime
                """,
                (relation.waiter_id, relation.target_id, relation.started_boottime,
                 relation.last_progress_boottime),
            )
        return relation

    def clear_wait(self, waiter_id: str) -> None:
        """대기자가 진행했거나 대기를 끝냈을 때 해당 관계를 제거한다."""

        waiter_id = self._validate_id(waiter_id, "waiter_id")
        with self._connect() as connection:
            connection.execute("DELETE FROM wait_relations WHERE waiter_id = ?", (waiter_id,))

    def replace_snapshot(self, relations: dict[str, str], now: float) -> None:
        """Atomically replace observed relations, preserving the age of an unchanged edge."""
        stamp = self._validate_time(now, "stamp")
        desired = {self._validate_id(waiter, "waiter_id"): self._validate_id(target, "target_id")
                   for waiter, target in relations.items() if waiter != target}
        with closing(self._connect()) as connection, connection:
            connection.execute("BEGIN IMMEDIATE")
            previous = {row["waiter_id"]: row for row in connection.execute("SELECT * FROM wait_relations")}
            for waiter in previous.keys() - desired.keys():
                connection.execute("DELETE FROM wait_relations WHERE waiter_id=?", (waiter,))
            for waiter, target in desired.items():
                row = previous.get(waiter)
                if (row is not None and row["target_id"] == target
                        and row["last_progress_boottime"] <= stamp):
                    continue
                connection.execute(
                    """INSERT INTO wait_relations VALUES (?, ?, ?, ?)
                        ON CONFLICT(waiter_id) DO UPDATE SET target_id=excluded.target_id,
                        started_boottime=excluded.started_boottime,
                        last_progress_boottime=excluded.last_progress_boottime""",
                    (waiter, target, stamp, stamp))

    def relations(self) -> tuple[WaitRelation, ...]:
        """SQLite에 남아 있는 대기 관계를 정렬된 불변 결과로 복원한다."""

        with closing(self._connect()) as connection:
            rows = connection.execute(
                """
                SELECT waiter_id, target_id, started_boottime, last_progress_boottime
                FROM wait_relations ORDER BY waiter_id
                """
            ).fetchall()
        return tuple(
            WaitRelation(row["waiter_id"], row["target_id"],
                         row["started_boottime"], row["last_progress_boottime"])
            for row in rows
        )

    def cycles(self) -> tuple[tuple[str, ...], ...]:
        """현재 대기 그래프의 순환을 중복 없이 반환한다.

        한 대기자가 동시에 하나의 대상만 기다린다는 D4 원장 모델에
        맞춰 각 정점에서 DFS를 수행한다. 순환이 발견되면 가장 작은
        식별자를 앞에 오도록 회전해 재시작·재검사에서도 결과 순서를
        안정적으로 유지한다. 순환이 없으면 빈 결과를 반환한다.
        """

        graph = {relation.waiter_id: relation.target_id for relation in self.relations()}
        found: set[tuple[str, ...]] = set()

        def canonicalize(path: list[str], start: str) -> tuple[str, ...]:
            cycle = path[path.index(start):]
            pivot = min(range(len(cycle)), key=cycle.__getitem__)
            return tuple(cycle[pivot:] + cycle[:pivot])

        def visit(node: str, path: list[str], positions: dict[str, int]) -> None:
            if node in positions:
                found.add(canonicalize(path, node))
                return
            if node not in graph:
                return
            positions[node] = len(path)
            path.append(node)
            visit(graph[node], path, positions)
            path.pop()
            positions.pop(node)

        for node in sorted(graph):
            visit(node, [], {})
        return tuple(sorted(found))

    def has_deadlock(self) -> bool:
        """순환 대기 하나라도 있으면 교착 후보로 보고한다."""

        return bool(self.cycles())

