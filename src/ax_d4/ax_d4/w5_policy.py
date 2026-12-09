"""D4 W5 보류 수명주기와 재시도 예산 원장.

이 모듈은 ROS 메시지의 상태값을 새로 정의하지 않는다. ``HoldStatus``와
``AttemptUsage``에 이미 정의된 숫자와 ``BudgetGrant``의 필드만 사용하여,
D4가 계약상 허용된 상태 전이와 예산 소비를 원자적으로 기록한다.
"""

from __future__ import annotations

import sqlite3
from contextlib import closing
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

from ax_d4.common_contract import make_execution_id


# HoldStatus.msg의 값이다. 숫자를 편의상 다시 정하지 않고 공통 계약과 맞춘다.
HOLD_PENDING = 0
HELD = 1
RECHECK = 2
RELEASED = 3
FAILED_ISOLATED = 4

# AttemptUsage.msg의 값이다. STARTED는 예산을 이미 차감한 상태다.
ATTEMPT_STARTED = 1
ATTEMPT_FINISHED = 2
ATTEMPT_UNCERTAIN = 3

_BUDGET_KINDS = {"GRASP_ATTEMPT", "REOBSERVATION", "RECOVERY_MOVE", "NAV_RETRY"}
_TERMINAL_HOLDS = {RELEASED, FAILED_ISOLATED}


class PolicyError(ValueError):
    """계약상 허용되지 않는 보류 전이 또는 예산 사용을 나타낸다."""


@dataclass(frozen=True)
class HoldRecord:
    """HoldStatus의 영속 필드 중 D4가 수명주기에 필요한 값을 담는다."""

    hold_id: str
    state: int
    reason_code: str
    task_id: str = ""
    precondition_id: str = ""
    failure_event_id: str = ""
    recovery_context_id: str = ""


@dataclass(frozen=True)
class BudgetView:
    """QueryBudget 한 grant의 조회 결과.

    ``used_attempts``에는 STARTED 기록 전체가 포함된다. 따라서 FINISHED와
    UNCERTAIN 모두 이미 소비한 시도이며, ``uncertain_attempts``는 그중 실제
    결과 대조 전까지 예약을 유지해야 하는 건수만 따로 보여 준다.
    """

    budget_grant_id: str
    kind: str
    granted_attempts: int
    time_budget_s: float
    used_attempts: int
    uncertain_attempts: int
    elapsed_s: float
    frozen: bool


class W5PolicyLedger:
    """보류 전이와 재시도 예산을 SQLite에 저장하는 D4 내부 원장.

    원장 파일을 다시 열면 holds, budgets, attempts를 그대로 복원한다.
    따라서 프로세스가 재시작되어도 이미 사용한 예산이나 종료된 보류가
    초기화되지 않는다. 실제 ROS publisher/service 연결은 이 클래스의
    범위가 아니며, 호출자는 계약 메시지를 이 정책에 변환해 전달해야 한다.
    """

    def __init__(self, database_path: str | Path, *, read_only=False):
        self.database_path = str(database_path)
        self.read_only = read_only
        if self.read_only:
            self.database_path = Path(self.database_path).resolve(strict=True).as_uri() + '?mode=ro'
        else:
            Path(self.database_path).parent.mkdir(parents=True, exist_ok=True)
            self._initialize()

    def _connect(self) -> sqlite3.Connection:
        connection = sqlite3.connect(self.database_path, uri=self.read_only)
        connection.row_factory = sqlite3.Row
        return connection

    def _initialize(self) -> None:
        """원장 표를 만들되 이미 기록된 W4 데이터는 건드리지 않는다."""
        with closing(self._connect()) as connection:
            connection.executescript(
                """
                CREATE TABLE IF NOT EXISTS w5_holds (
                    hold_id TEXT PRIMARY KEY,
                    state INTEGER NOT NULL,
                    reason_code TEXT NOT NULL,
                    task_id TEXT NOT NULL,
                    precondition_id TEXT NOT NULL,
                    failure_event_id TEXT NOT NULL,
                    recovery_context_id TEXT NOT NULL
                );
                CREATE TABLE IF NOT EXISTS w5_budgets (
                    budget_grant_id TEXT PRIMARY KEY,
                    recovery_context_id TEXT NOT NULL,
                    kind TEXT NOT NULL,
                    granted_attempts INTEGER NOT NULL,
                    time_budget_s REAL NOT NULL,
                    allowed_execution_ids TEXT NOT NULL
                    ,frozen INTEGER NOT NULL DEFAULT 0
                );
                CREATE TABLE IF NOT EXISTS w5_attempts (
                    execution_id TEXT PRIMARY KEY,
                    budget_grant_id TEXT NOT NULL,
                    attempt_index INTEGER NOT NULL,
                    kind TEXT NOT NULL,
                    state INTEGER NOT NULL,
                    started_at_sec INTEGER NOT NULL,
                    started_at_nanosec INTEGER NOT NULL,
                    elapsed_s REAL NOT NULL DEFAULT 0,
                    FOREIGN KEY(budget_grant_id) REFERENCES w5_budgets(budget_grant_id)
                );
                """
            )
            # W5 원장을 먼저 만든 버전에서 실행해도 기존 예산 기록은 보존한다.
            # 새 frozen 열은 QueryBudget의 동결 여부를 저장하기 위한 계약 필드다.
            columns = {row["name"] for row in connection.execute("PRAGMA table_info(w5_budgets)")}
            if "frozen" not in columns:
                connection.execute(
                    "ALTER TABLE w5_budgets ADD COLUMN frozen INTEGER NOT NULL DEFAULT 0"
                )
            connection.commit()

    def create_hold(self, hold: HoldRecord) -> HoldRecord:
        """새 보류를 HOLD_PENDING으로 접수한다.

        계약상 새 보류는 먼저 다음 단계 차단을 적용한 PENDING으로 접수한다.
        이미 같은 hold_id가 있으면 재전송으로 보고 원래 기록을 반환한다.
        다른 내용으로 같은 ID를 덮어쓰지 않아 중복·변조를 막는다.
        """
        if not hold.hold_id or hold.state != HOLD_PENDING or not hold.reason_code:
            raise PolicyError("new hold must start at HOLD_PENDING")
        with closing(self._connect()) as connection:
            old = connection.execute(
                "SELECT * FROM w5_holds WHERE hold_id=?", (hold.hold_id,)
            ).fetchone()
            if old:
                existing = self._hold_from_row(old)
                if existing != hold:
                    raise PolicyError("hold_id already exists with different content")
                return existing
            connection.execute(
                "INSERT INTO w5_holds VALUES (?,?,?,?,?,?,?)",
                (hold.hold_id, hold.state, hold.reason_code, hold.task_id,
                 hold.precondition_id, hold.failure_event_id,
                 hold.recovery_context_id),
            )
            connection.commit()
        return hold

    def transition_hold(
        self,
        hold_id: str,
        target_state: int,
        *,
        safe_boundary_confirmed: bool = False,
        reason_resolved: bool = False,
        recovery_exhausted: bool = False,
    ) -> HoldRecord:
        """계약에 정의된 보류 전이만 원자적으로 적용한다.

        PENDING은 안전 경계 확인 뒤 HELD로 가며, 경계 확인에 실패하면
        RECHECK로 간다. HELD의 재판정 요청은 RECHECK로만 이동한다.
        RECHECK는 원인·정지·물체·배정·인계 조건이 모두 확인된 경우에만
        RELEASED가 되고, 복구 실패·미지원·예산 소진이 확정된 경우에만
        FAILED_ISOLATED가 된다. 종료 상태에서 다시 실행 상태로 되돌리는
        전이는 계약에 없으므로 거절한다.
        """
        if target_state not in {HOLD_PENDING, HELD, RECHECK, RELEASED, FAILED_ISOLATED}:
            raise PolicyError("unknown HoldStatus state")
        with closing(self._connect()) as connection:
            connection.execute("BEGIN IMMEDIATE")
            row = connection.execute(
                "SELECT * FROM w5_holds WHERE hold_id=?", (hold_id,)
            ).fetchone()
            if row is None:
                raise PolicyError("hold_id is not registered")
            current = int(row["state"])
            allowed = False
            if current == HOLD_PENDING and target_state == HELD:
                allowed = safe_boundary_confirmed
            elif current == HOLD_PENDING and target_state == RECHECK:
                allowed = not safe_boundary_confirmed
            elif current == HELD and target_state == RECHECK:
                allowed = True
            elif current == RECHECK and target_state == HELD:
                # 재개는 안전 경계뿐 아니라 이 보류의 복구 문맥에 남은 예산도
                # 필요하다. 예산이 모두 소진되면 FAILED_ISOLATED 경로만 허용한다.
                has_remaining_budget = self._context_has_remaining_budget(
                    connection, row["recovery_context_id"]
                )
                allowed = (
                    safe_boundary_confirmed
                    and not recovery_exhausted
                    and has_remaining_budget
                )
            elif current == RECHECK and target_state == RELEASED:
                allowed = reason_resolved and safe_boundary_confirmed
            elif current == RECHECK and target_state == FAILED_ISOLATED:
                allowed = recovery_exhausted
            if not allowed:
                raise PolicyError(f"invalid hold transition {current}->{target_state}")
            connection.execute("UPDATE w5_holds SET state=? WHERE hold_id=?",
                               (target_state, hold_id))
            connection.commit()
            updated = connection.execute(
                "SELECT * FROM w5_holds WHERE hold_id=?", (hold_id,)
            ).fetchone()
        return self._hold_from_row(updated)

    def register_budget(
        self,
        budget_grant_id: str,
        recovery_context_id: str,
        kind: str,
        granted_attempts: int,
        allowed_execution_ids: list[str],
        time_budget_s: float,
    ) -> BudgetView:
        """D가 위임한 예산을 등록한다.

        ``granted_attempts``와 ``time_budget_s``는 메시지의 값을 그대로
        적용한다. 임의의 기본 횟수나 자동 증액을 넣지 않으며, 허용 목록
        밖의 execution_id는 이후 시작 단계에서 거절한다.
        """
        if not budget_grant_id or not recovery_context_id or kind not in _BUDGET_KINDS:
            raise PolicyError("invalid BudgetGrant identity or kind")
        if type(granted_attempts) is not int or granted_attempts < 0:
            raise PolicyError("granted_attempts must be a non-negative integer")
        if type(time_budget_s) not in (int, float) or time_budget_s <= 0:
            raise PolicyError("time_budget_s must be positive")
        if not allowed_execution_ids or len(set(allowed_execution_ids)) != len(allowed_execution_ids):
            raise PolicyError("allowed_execution_ids must be non-empty and unique")
        encoded_ids = "\n".join(allowed_execution_ids)
        with closing(self._connect()) as connection:
            old = connection.execute(
                "SELECT * FROM w5_budgets WHERE budget_grant_id=?", (budget_grant_id,)
            ).fetchone()
            if old:
                if tuple(old[:6]) != (budget_grant_id, recovery_context_id, kind,
                                      granted_attempts, float(time_budget_s), encoded_ids):
                    raise PolicyError("budget_grant_id already exists with different content")
            else:
                connection.execute(
                    "INSERT INTO w5_budgets "
                    "(budget_grant_id, recovery_context_id, kind, granted_attempts, "
                    "time_budget_s, allowed_execution_ids, frozen) VALUES (?,?,?,?,?,?,?)",
                    (budget_grant_id, recovery_context_id, kind, granted_attempts,
                     float(time_budget_s), encoded_ids, 0),
                )
                connection.commit()
        return self.budget(budget_grant_id)

    def start_attempt(
        self,
        budget_grant_id: str,
        execution_id: str,
        attempt_index: int,
        started_at_sec: int,
        started_at_nanosec: int,
        execution_ref: Mapping[str, object] | None = None,
    ) -> None:
        """허용된 execution_id의 새 시도를 예산에서 원자적으로 차감한다.

        SQLite의 즉시 트랜잭션 안에서 중복 execution_id, 허용 목록, 이미
        시작된 횟수, 시간 예산을 함께 검사한다. 따라서 프로세스가 동시에
        같은 시도를 받거나 재시작 후 재전송을 받아도 한 번만 기록된다.
        결과가 UNCERTAIN이어도 시작분은 환불하지 않고 예약으로 남긴다.
        """
        if not execution_id or type(attempt_index) is not int or attempt_index < 0:
            raise PolicyError("invalid attempt identity")
        if execution_ref is not None:
            self._validate_execution_ref(execution_ref, execution_id, attempt_index)
        with closing(self._connect()) as connection:
            connection.execute("BEGIN IMMEDIATE")
            budget = connection.execute(
                "SELECT * FROM w5_budgets WHERE budget_grant_id=?", (budget_grant_id,)
            ).fetchone()
            if budget is None:
                raise PolicyError("budget_grant_id is not registered")
            if bool(budget["frozen"]):
                raise PolicyError("budget is frozen pending D4 reconciliation")
            if execution_id not in budget["allowed_execution_ids"].split("\n"):
                raise PolicyError("execution_id is outside the budget allow-list")
            if connection.execute(
                "SELECT 1 FROM w5_attempts WHERE execution_id=?", (execution_id,)
            ).fetchone():
                raise PolicyError("execution_id was already started")
            used = connection.execute(
                "SELECT COUNT(*) FROM w5_attempts WHERE budget_grant_id=?",
                (budget_grant_id,),
            ).fetchone()[0]
            elapsed = connection.execute(
                "SELECT COALESCE(SUM(elapsed_s), 0) FROM w5_attempts WHERE budget_grant_id=?",
                (budget_grant_id,),
            ).fetchone()[0]
            if used >= int(budget["granted_attempts"]):
                raise PolicyError("attempt budget exhausted")
            if float(elapsed) >= float(budget["time_budget_s"]):
                raise PolicyError("time budget exhausted")
            connection.execute(
                "INSERT INTO w5_attempts VALUES (?,?,?,?,?,?,?,?)",
                (execution_id, budget_grant_id, attempt_index, budget["kind"],
                 ATTEMPT_STARTED, started_at_sec, started_at_nanosec, 0.0),
            )
            connection.commit()

    def finish_attempt(self, execution_id: str, state: int, elapsed_s: float) -> None:
        """시도 결과를 FINISHED 또는 UNCERTAIN으로 기록한다.

        UNCERTAIN은 실제 상태 대조 전까지 예산을 계속 점유한다. 어느 결과도
        이미 차감된 시도를 되돌리거나 같은 execution_id를 재실행하게 만들지
        않는다. 미확정 결과의 재개·재시도 여부는 새 계약 입력과 D4 판정이
        정해진 뒤에만 가능하다.
        """
        if state not in {ATTEMPT_FINISHED, ATTEMPT_UNCERTAIN}:
            raise PolicyError("attempt must finish as FINISHED or UNCERTAIN")
        if type(elapsed_s) not in (int, float) or elapsed_s < 0:
            raise PolicyError("elapsed_s must be non-negative")
        with closing(self._connect()) as connection:
            connection.execute("BEGIN IMMEDIATE")
            row = connection.execute(
                "SELECT state FROM w5_attempts WHERE execution_id=?", (execution_id,)
            ).fetchone()
            if row is None or row["state"] != ATTEMPT_STARTED:
                raise PolicyError("attempt is missing or already finished")
            connection.execute(
                "UPDATE w5_attempts SET state=?, elapsed_s=? WHERE execution_id=?",
                (state, float(elapsed_s), execution_id),
            )
            connection.commit()

    def budget(self, budget_grant_id: str) -> BudgetView:
        """현재 예산 사용량을 QueryBudget 규칙으로 SQLite에서 다시 계산한다."""
        with closing(self._connect()) as connection:
            budget = connection.execute(
                "SELECT * FROM w5_budgets WHERE budget_grant_id=?", (budget_grant_id,)
            ).fetchone()
            if budget is None:
                raise PolicyError("budget_grant_id is not registered")
            used, uncertain, elapsed = connection.execute(
                "SELECT COUNT(*), COALESCE(SUM(CASE WHEN state=? THEN 1 ELSE 0 END), 0), "
                "COALESCE(SUM(elapsed_s), 0) FROM w5_attempts WHERE budget_grant_id=?",
                (ATTEMPT_UNCERTAIN, budget_grant_id),
            ).fetchone()
        return BudgetView(budget["budget_grant_id"], budget["kind"],
                          int(budget["granted_attempts"]), float(budget["time_budget_s"]),
                          int(used), int(uncertain), float(elapsed), bool(budget["frozen"]))

    def set_budget_frozen(self, budget_grant_id: str, frozen: bool) -> BudgetView:
        """D4 시계·부팅 체크포인트 대조 결과를 예산 동결 상태로 저장한다.

        이 함수는 동결 사유를 추정하지 않는다. 호스트·부팅 변경이나 원장
        불신을 판정하는 상위 D4 복원 로직이 계약에 맞게 결정한 결과만 받는다.
        동결 중에는 새 시도를 시작할 수 없고, 기존 UNCERTAIN 예약은 그대로
        보존되므로 재시작 때 예산을 자동으로 늘리거나 환불하지 않는다.
        """
        if type(frozen) is not bool:
            raise PolicyError("frozen must be a bool")
        with closing(self._connect()) as connection:
            updated = connection.execute(
                "UPDATE w5_budgets SET frozen=? WHERE budget_grant_id=?",
                (int(frozen), budget_grant_id),
            )
            if updated.rowcount != 1:
                raise PolicyError("budget_grant_id is not registered")
            connection.commit()
        return self.budget(budget_grant_id)

    def budgets_for_context(self, recovery_context_id: str) -> list[BudgetView]:
        """QueryBudget 응답을 만들 수 있도록 문맥의 grant별 사용량을 반환한다."""
        if not recovery_context_id:
            raise PolicyError("recovery_context_id is required")
        with closing(self._connect()) as connection:
            rows = connection.execute(
                "SELECT budget_grant_id FROM w5_budgets "
                "WHERE recovery_context_id=? ORDER BY budget_grant_id",
                (recovery_context_id,),
            ).fetchall()
        return [self.budget(row["budget_grant_id"]) for row in rows]

    def budget_records(self, recovery_context_id="", task_id=""):
        """Read grant definitions and their usage from one committed ledger snapshot."""
        if not recovery_context_id and not task_id:
            raise PolicyError("a recovery context or task ID is required")
        with closing(self._connect()) as connection:
            connection.execute("BEGIN")
            if task_id:
                contexts = [row[0] for row in connection.execute(
                    "SELECT DISTINCT recovery_context_id FROM w5_holds "
                    "WHERE task_id=? AND recovery_context_id<>'' ORDER BY recovery_context_id", (task_id,))]
                if recovery_context_id:
                    if recovery_context_id not in contexts:
                        return ()
                elif len(contexts) == 1:
                    recovery_context_id = contexts[0]
                else:
                    return ()
            rows = connection.execute(
                """SELECT b.*, COUNT(a.execution_id) AS used,
                          COALESCE(SUM(CASE WHEN a.state=? THEN 1 ELSE 0 END), 0) AS uncertain,
                          COALESCE(SUM(a.elapsed_s), 0) AS elapsed
                   FROM w5_budgets b LEFT JOIN w5_attempts a USING (budget_grant_id)
                   WHERE b.recovery_context_id=? GROUP BY b.budget_grant_id
                   ORDER BY b.budget_grant_id""",
                (ATTEMPT_UNCERTAIN, recovery_context_id)).fetchall()
        return tuple({
            'grant': {'budget_grant_id': row['budget_grant_id'], 'recovery_context_id': row['recovery_context_id'],
                      'kind': row['kind'], 'granted_attempts': row['granted_attempts'],
                      'time_budget_s': row['time_budget_s'],
                      'allowed_execution_ids': row['allowed_execution_ids'].splitlines()},
            'used_attempts': row['used'], 'uncertain_attempts': row['uncertain'],
            'used_time_s': row['elapsed'], 'frozen': bool(row['frozen']),
        } for row in rows)

    @staticmethod
    def _context_has_remaining_budget(connection: sqlite3.Connection,
                                      recovery_context_id: str) -> bool:
        """연결된 문맥에서 새 시도를 허용할 grant가 하나라도 있는지 확인한다."""
        if not recovery_context_id:
            # 아직 문맥 ID를 계약 입력으로 받지 못한 구형 내부 기록은 이
            # 원장이 잔여 예산을 연결할 수 없으므로 기존 전이 호환을 유지한다.
            return True
        rows = connection.execute(
            "SELECT budget_grant_id, granted_attempts, time_budget_s, frozen "
            "FROM w5_budgets WHERE recovery_context_id=?",
            (recovery_context_id,),
        ).fetchall()
        for budget in rows:
            used, elapsed = connection.execute(
                "SELECT COUNT(*), COALESCE(SUM(elapsed_s), 0) "
                "FROM w5_attempts WHERE budget_grant_id=?",
                (budget["budget_grant_id"],),
            ).fetchone()
            if not budget["frozen"] and used < budget["granted_attempts"] \
                    and float(elapsed) < float(budget["time_budget_s"]):
                return True
        return False

    @staticmethod
    def _validate_execution_ref(execution_ref: Mapping[str, object],
                                execution_id: str, attempt_index: int) -> None:
        """공통 ExecutionRef에서 ID와 시도 순번을 다시 계산해 대조한다.

        이 검사는 D4가 새로운 ID를 발급하는 기능이 아니다. 호출자가 전달한
        계약 필드가 D-03의 ``derive-v1`` 결과와 일치하는지 확인하는 방어막이며,
        메타데이터가 없는 기존 내부 호출은 별도 통합 어댑터에서 보완해야 한다.
        """
        if execution_ref.get("derive_rule_version") != "derive-v1":
            raise PolicyError("unsupported execution_id derive rule")
        if execution_ref.get("attempt_index") != attempt_index:
            raise PolicyError("attempt_index does not match ExecutionRef")
        try:
            expected = make_execution_id(
                execution_ref["root_execution_id"],
                execution_ref["step_key"],
                execution_ref["operation"],
                attempt_index,
            )
        except (KeyError, TypeError, ValueError) as error:
            raise PolicyError("invalid ExecutionRef fields") from error
        if execution_id != expected:
            raise PolicyError("execution_id does not match ExecutionRef")

    @staticmethod
    def _hold_from_row(row: sqlite3.Row) -> HoldRecord:
        return HoldRecord(row["hold_id"], int(row["state"]), row["reason_code"],
                          row["task_id"], row["precondition_id"],
                          row["failure_event_id"], row["recovery_context_id"])
