#!/usr/bin/env python3
"""D1 local durable execution ledger. Does not grant permission or drive actuators."""
import json
import math
import sqlite3
import time
import uuid
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class RetryApproval:
    """Local view of a release and budget already validated and reserved by D."""

    previous_id: str
    hold_id: str
    context_id: str
    grant_id: str
    allowed_ids: tuple
    attempts: int
    time_budget: float
    deadline: float

    @classmethod
    def from_dispatch(cls, robot, previous_id, released_hold, grant, deadline):
        if (released_hold.state != released_hold.RELEASED or not released_hold.hold_id
                or robot not in released_hold.scope_robot_ids
                or not grant.recovery_context_id
                or released_hold.recovery_context_id != grant.recovery_context_id):
            raise ValueError('D has not released the matching robot and recovery context')
        ids = tuple(sorted(grant.allowed_execution_ids))
        if (grant.kind != 'NAV_RETRY' or not grant.budget_grant_id
                or grant.granted_attempts <= 0 or not ids or not all(ids)
                or len(set(ids)) != len(ids)
                or not math.isfinite(grant.time_budget_s) or grant.time_budget_s <= 0
                or not math.isfinite(deadline)):
            raise ValueError('Invalid NAV_RETRY grant')
        return cls(previous_id, released_hold.hold_id, grant.recovery_context_id,
                   grant.budget_grant_id, ids, grant.granted_attempts,
                   grant.time_budget_s, deadline)


class ExecutionLedger:
    """Commit before transmission; unresolved executions keep the robot reserved."""

    TERMINAL = {'REJECTED', 'ABORTED', 'CANCELED', 'ARRIVED'}

    def __init__(self, path):
        self.db = sqlite3.connect(str(path), isolation_level=None)
        self.db.row_factory = sqlite3.Row
        self.db.execute('PRAGMA synchronous=FULL')
        self.db.execute('''CREATE TABLE IF NOT EXISTS executions (
            execution_id TEXT PRIMARY KEY, robot TEXT NOT NULL,
            request TEXT NOT NULL, goal_uuid TEXT NOT NULL UNIQUE,
            state TEXT NOT NULL, detail TEXT NOT NULL DEFAULT '')''')
        self.db.execute('''CREATE TABLE IF NOT EXISTS holds (
            robot TEXT PRIMARY KEY, execution_id TEXT NOT NULL, reason TEXT NOT NULL)''')
        self.db.execute('''CREATE TABLE IF NOT EXISTS reconciliations (
            execution_id TEXT PRIMARY KEY, outcome TEXT NOT NULL, detail TEXT NOT NULL)''')
        self.db.execute('''CREATE TABLE IF NOT EXISTS nav_retries (
            execution_id TEXT PRIMARY KEY, previous_id TEXT NOT NULL UNIQUE,
            hold_reason TEXT NOT NULL, hold_id TEXT NOT NULL, grant_id TEXT NOT NULL,
            grant_terms TEXT NOT NULL, boot_id TEXT NOT NULL, deadline REAL NOT NULL)''')
        # W3 ledgers only held failures caused by the input watchdog.
        self.db.execute('''INSERT OR IGNORE INTO holds (robot, execution_id, reason)
            SELECT robot, execution_id, 'NAV2_' || state FROM executions
            WHERE state IN ('ABORTED','CANCELED') AND rowid IN
                (SELECT max(rowid) FROM executions GROUP BY robot)''')

    def close(self):
        self.db.close()

    def get(self, execution_id):
        row = self.db.execute('SELECT * FROM executions WHERE execution_id=?',
                              (execution_id,)).fetchone()
        return dict(row) if row else None

    def record_reconciliation(self, execution_id, outcome, detail=''):
        self.db.execute('''INSERT INTO reconciliations VALUES (?, ?, ?)
            ON CONFLICT(execution_id) DO UPDATE SET outcome=excluded.outcome, detail=excluded.detail''',
                        (execution_id, outcome, detail[:512]))

    def last_reconciliation(self, execution_id):
        row = self.db.execute('SELECT * FROM reconciliations WHERE execution_id=?',
                              (execution_id,)).fetchone()
        return dict(row) if row else None

    def hold(self, robot, execution_id, reason):
        # First cause survives cancel/result updates and process restart.
        self.db.execute('INSERT OR IGNORE INTO holds VALUES (?,?,?)',
                        (robot, execution_id, reason))

    def held(self, robot):
        row = self.db.execute('SELECT * FROM holds WHERE robot=?', (robot,)).fetchone()
        return dict(row) if row else None

    def _reserve_retry(self, approval, key, robot, request, hold):
        previous = self.get(approval.previous_id)
        if (not hold or hold['execution_id'] != approval.previous_id or not previous
                or previous['robot'] != robot or previous['request'] != request
                or previous['state'] not in ('CANCELED', 'ABORTED', 'REJECTED')):
            raise ValueError('Retry must match held terminal execution, assignment and goal')
        if key not in approval.allowed_ids or key == approval.previous_id:
            raise ValueError('New execution ID not granted')
        if self.db.execute('SELECT 1 FROM nav_retries WHERE hold_id=?', (approval.hold_id,)).fetchone():
            raise ValueError('This D hold release was already used for a different failure')
        # D owns the group-wide budget. This receipt only constrains local consumption.
        now = time.clock_gettime(time.CLOCK_BOOTTIME)
        boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        terms = json.dumps([approval.context_id, approval.allowed_ids, approval.attempts,
                            approval.time_budget], allow_nan=False)
        used = self.db.execute('SELECT grant_terms, boot_id, deadline FROM nav_retries '
                               'WHERE grant_id=?', (approval.grant_id,)).fetchall()
        if len(used) >= approval.attempts:
            raise ValueError('NAV_RETRY grant exhausted')
        deadline = min(approval.deadline, now + approval.time_budget)
        for record in used:
            if record['grant_terms'] != terms or record['boot_id'] != boot_id:
                raise ValueError('Grant identity, terms or boot changed')
            deadline = min(deadline, record['deadline'])
        if now >= deadline:
            raise ValueError('NAV_RETRY grant expired')
        self.db.execute('INSERT INTO nav_retries VALUES (?,?,?,?,?,?,?,?)',
                        (key, approval.previous_id, hold['reason'], approval.hold_id,
                         approval.grant_id, terms, boot_id, deadline))
        self.db.execute('DELETE FROM holds WHERE robot=? AND execution_id=?',
                        (robot, approval.previous_id))

    def retry_deadline(self, execution_id):
        row = self.db.execute('SELECT deadline FROM nav_retries WHERE execution_id=?',
                              (execution_id,)).fetchone()
        return row['deadline'] if row else None

    def _complete_corridor_handoff(self, previous_id, execution_id, robot, fields, hold):
        previous = self.get(previous_id)
        if (not hold or hold['execution_id'] != previous_id or hold['reason'] != 'NAV2_CANCELED'
                or not previous or previous['robot'] != robot or previous['state'] != 'CANCELED'):
            raise ValueError('Corridor handoff requires the planned canceled approach without a safety hold')
        saved = json.loads(previous['request'])
        if (saved.get('staging_for') != execution_id or saved['assignment_id'] != fields['assignment_id']
                or saved['assignment_generation'] != fields['assignment_generation']):
            raise ValueError('Corridor handoff does not match the saved approach and assignment')
        self.db.execute('DELETE FROM holds WHERE robot=? AND execution_id=?', (robot, previous_id))

    def reserve(self, execution_id, robot, assignment_id, assignment_generation, x, y, yaw,
                *, retry=None, check_ready=None, precise_stop=False, staging_for='', corridor_handoff=None):
        if not execution_id or not assignment_id or robot not in (
                'robot_1', 'robot_2', 'robot_3', 'robot_4'):
            raise ValueError('Execution ID, assignment ID and supported robot required')
        if (type(assignment_generation) is not int or assignment_generation < 0
                or not all(math.isfinite(v) for v in (x, y, yaw))):
            raise ValueError('Finite map goal and nonnegative assignment generation required')
        fields = dict(assignment_id=assignment_id,
            assignment_generation=assignment_generation, frame='map',
            x=float(x), y=float(y), yaw=float(yaw))
        if staging_for:
            if not isinstance(staging_for, str) or staging_for == execution_id:
                raise ValueError('Approach needs a distinct planned crossing execution ID')
            fields['staging_for'] = staging_for
        if corridor_handoff is not None:
            previous_id, grant_id = corridor_handoff
            if (retry is not None or staging_for or check_ready is None or not previous_id or not grant_id):
                raise ValueError('Corridor handoff requires a staged approach and a checked grant')
            fields.update(staging_execution_id=previous_id, corridor_grant_id=grant_id)
        legacy_request = json.dumps(fields, sort_keys=True, allow_nan=False)
        if type(precise_stop) is not bool and precise_stop != 'destination':
            raise ValueError('Unknown waiting stop profile')
        request = (json.dumps({**fields, 'precise_stop': precise_stop}, sort_keys=True, allow_nan=False)
                   if precise_stop else legacy_request)
        self.db.execute('BEGIN IMMEDIATE')
        try:
            old = self.get(execution_id)
            if old:
                matches = old['request'] == request or (precise_stop and old['request'] == legacy_request)
                if precise_stop == 'destination':
                    matches = matches or json.loads(old['request']) == {**fields, 'precise_stop': True}
                if old['robot'] != robot or not matches:
                    raise ValueError('Execution ID already bound to different arguments')
                if retry is not None:
                    receipt = self.db.execute('SELECT previous_id, hold_id, grant_id FROM '
                        'nav_retries WHERE execution_id=?', (execution_id,)).fetchone()
                    if not receipt or tuple(receipt) != (retry.previous_id, retry.hold_id, retry.grant_id):
                        raise ValueError('Execution ID already bound to another dispatch')
                self.db.execute('COMMIT')
                return old, False
            hold = self.held(robot)
            if hold and retry is None and corridor_handoff is None:
                raise ValueError('Robot held; input recovery does not authorize resumption')
            active = self.db.execute("SELECT execution_id FROM executions WHERE robot=? "
                "AND state NOT IN ('REJECTED','ABORTED','CANCELED','ARRIVED')", (robot,)).fetchone()
            if active:
                raise ValueError('Robot has an unresolved execution: ' + active[0])
            if check_ready:
                check_ready()
            if retry is not None:
                self._reserve_retry(retry, execution_id, robot, request, hold)
            if corridor_handoff is not None:
                self._complete_corridor_handoff(previous_id, execution_id, robot, fields, hold)
            self.db.execute('INSERT INTO executions VALUES (?,?,?,?,?,?)',
                (execution_id, robot, request, uuid.uuid4().hex, 'PREPARED', ''))
            self.db.execute('COMMIT')
        except BaseException:
            self.db.execute('ROLLBACK')
            raise
        return self.get(execution_id), True

    def transition(self, execution_id, expected, state, detail=''):
        cursor = self.db.execute('UPDATE executions SET state=?, detail=? '
            'WHERE execution_id=? AND state=?', (state, detail, execution_id, expected))
        if cursor.rowcount != 1:
            raise ValueError('Unexpected or missing execution state')

    def rejected(self, execution_id):
        self.db.execute('BEGIN IMMEDIATE')
        try:
            self.transition(execution_id, 'SENDING', 'REJECTED')
            if self.retry_deadline(execution_id) is not None:
                self.hold(self.get(execution_id)['robot'], execution_id, 'NAV2_RETRY_REJECTED')
            self.db.execute('COMMIT')
        except BaseException:
            self.db.execute('ROLLBACK')
            raise

    def record_result(self, execution_id, status, *, reconciled=False, error_code=0, error_msg=''):
        state = {4: 'ARRIVED', 5: 'CANCELED', 6: 'ABORTED'}.get(status, 'UNKNOWN')
        self.db.execute('BEGIN IMMEDIATE')
        try:
            row = self.get(execution_id)
            if row is None:
                raise ValueError('No matching local goal')
            if reconciled and state == 'UNKNOWN':
                raise ValueError('Nav2 has no terminal result for the saved UUID')
            if reconciled and row['state'] == state:
                self.db.execute('COMMIT')
                return
            allowed = {'ACTIVE', 'CANCEL_REQUESTED'}
            if reconciled:
                allowed.update(('SENDING', 'UNKNOWN'))
            # Cancel acknowledgement can arrive after Nav2 finishes the same goal.
            # The live result callback still belongs to that original goal handle.
            late_result_after_cancel_rejection = (
                row['state'] == 'UNKNOWN' and row['detail'] == 'INPUT_CANCEL_REJECTED'
                and state != 'UNKNOWN'
            )
            if row['state'] not in allowed and not late_result_after_cancel_rejection:
                raise ValueError('Result conflicts with local execution state')
            if state in ('CANCELED', 'ABORTED', 'UNKNOWN'):
                self.hold(row['robot'], execution_id, 'NAV2_' + state)
            elif reconciled:
                self.hold(row['robot'], execution_id, 'NAV2_RECONCILED_' + state)
            detail = 'NAV2_STATUS_' + str(status)
            if error_code or error_msg:
                detail += ' ' + json.dumps(dict(error_code=error_code, error_msg=error_msg[:512]),
                                           ensure_ascii=False)
            self.transition(execution_id, row['state'], state, detail)
            self.db.execute('COMMIT')
        except BaseException:
            self.db.execute('ROLLBACK')
            raise


class NavigationExecution:
    """Transport-independent state machine; callbacks carry the same execution ID."""

    def __init__(self, ledger):
        self.ledger = ledger

    def submit(self, send, **request):
        row, created = self.ledger.reserve(**request)
        if not created:
            return row  # Never replay even PREPARED after a process interruption.
        key = row['execution_id']
        self.ledger.transition(key, 'PREPARED', 'SENDING')
        try:
            send(row)
        except Exception as error:
            self.ledger.transition(key, 'SENDING', 'UNKNOWN', str(error))
            raise
        return self.ledger.get(key)

    def accepted(self, execution_id, accepted):
        if accepted:
            self.ledger.transition(execution_id, 'SENDING', 'ACTIVE')
        else:
            self.ledger.rejected(execution_id)

    def cancel(self, execution_id, send_cancel):
        row = self.ledger.get(execution_id)
        if not row or row['state'] != 'ACTIVE':
            raise ValueError('Only the active owned goal can be canceled')
        self.ledger.transition(execution_id, 'ACTIVE', 'CANCEL_REQUESTED')
        try:
            send_cancel(row)
        except Exception as error:
            self.ledger.transition(execution_id, 'CANCEL_REQUESTED', 'UNKNOWN', str(error))
            raise

    def cancel_response(self, execution_id, accepted):
        # Cancellation acknowledgment is not a terminal Action result or actual stop.
        if not accepted:
            self.ledger.transition(execution_id, 'CANCEL_REQUESTED', 'ACTIVE', 'CANCEL_REJECTED')

    def result(self, execution_id, status, *, error_code=0, error_msg=''):
        self.ledger.record_result(execution_id, status, error_code=error_code, error_msg=error_msg)
