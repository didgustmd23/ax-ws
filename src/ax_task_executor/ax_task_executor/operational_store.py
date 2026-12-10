"""실제 작업의 접수·전송 의도·결과를 기록하고 재시작 중복 구동을 차단합니다."""

import fcntl
import json
from pathlib import Path
import sqlite3
import threading


class OperationalStore:
    """모의 결과 원장과 분리하며 미완료 작업은 재계산하거나 재전송하지 않습니다."""

    def __init__(self, path, robot_id, interrupted_result):
        """같은 로봇 원장의 중복 생산자를 먼저 잠그고 중단 작업을 미확정으로 복구합니다."""
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.robot_id = robot_id
        self.lock = threading.RLock()
        self.owner = open(str(path) + '.' + robot_id + '.lock', 'a')
        try:
            # 다른 프로세스가 실행 중인 행을 재시작 작업으로 오인해 덮어쓰지 않는다.
            fcntl.flock(self.owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.db = sqlite3.connect(path, isolation_level=None, check_same_thread=False)
            self.db.row_factory = sqlite3.Row
            self.db.execute('PRAGMA journal_mode=WAL')
            self.db.execute('PRAGMA synchronous=FULL')
            self.db.execute('CREATE TABLE IF NOT EXISTS operational ('
                            'robot TEXT, id TEXT, fingerprint TEXT, request TEXT, phase TEXT, '
                            'child_uuid TEXT, result TEXT, recovery_hold INTEGER DEFAULT 0, '
                            'PRIMARY KEY(robot,id))')
            self.db.execute('CREATE TABLE IF NOT EXISTS operational_events ('
                            'robot TEXT, id TEXT, phase TEXT, child_uuid TEXT)')
            self.db.execute('BEGIN IMMEDIATE')
            for row in self.db.execute(
                    'SELECT id FROM operational WHERE robot=? AND result IS NULL',
                    (robot_id,)).fetchall():
                self.db.execute('UPDATE operational SET phase=?, result=?, recovery_hold=1 '
                                'WHERE robot=? AND id=?',
                                ('UNCERTAIN', json.dumps(interrupted_result), robot_id, row['id']))
                self.db.execute('INSERT INTO operational_events VALUES (?,?,?,?)',
                                (robot_id, row['id'], 'RECOVERED_UNCERTAIN', ''))
            self.db.execute('COMMIT')
        except Exception:
            if hasattr(self, 'db'):
                self.db.close()
            self.owner.close()
            raise

    def lookup(self, execution_id):
        """원본 요청과 저장 결과만 읽으며 조회로 작업을 다시 시작하지 않습니다."""
        with self.lock:
            row = self.db.execute('SELECT * FROM operational WHERE robot=? AND id=?',
                                  (self.robot_id, execution_id)).fetchone()
            if row is None:
                return None
            value = dict(row)
            value['request'] = json.loads(value['request'])
            value['result'] = json.loads(value['result']) if value['result'] else None
            return value

    def blocked(self):
        """미확정 작업의 물리 상태를 확인하기 전에는 새 실제 작업을 수락하지 않습니다."""
        with self.lock:
            return self.db.execute('SELECT 1 FROM operational WHERE robot=? AND recovery_hold=1',
                                   (self.robot_id,)).fetchone() is not None

    def recovery(self):
        """재시작 보류를 상태 토픽에도 알릴 수 있도록 최근 미확정 요청을 읽습니다."""
        with self.lock:
            row = self.db.execute('SELECT id FROM operational WHERE robot=? AND recovery_hold=1 '
                                  'ORDER BY rowid DESC LIMIT 1', (self.robot_id,)).fetchone()
            return self.lookup(row['id']) if row else None

    def reserve(self, execution_id, fingerprint, request):
        """Goal 수락 응답 전에 요청을 FULL 커밋하며 동일 ID의 다른 인자는 거절합니다."""
        with self.lock:
            row = self.lookup(execution_id)
            if row is not None:
                return row['fingerprint'] == fingerprint
            if self.blocked():
                return False
            self.db.execute('INSERT INTO operational VALUES (?,?,?,?,?,?,NULL,0)',
                            (self.robot_id, execution_id, fingerprint,
                             json.dumps(request), 'VALIDATING', ''))
            return True

    def checkpoint(self, execution_id, phase, child_uuid=None):
        """하위 전송 전에 UUID와 의도를 영속화합니다. 완료 작업은 수정하지 않습니다."""
        with self.lock:
            self.db.execute('BEGIN IMMEDIATE')
            try:
                row = self.lookup(execution_id)
                if row is None or row['result'] is not None:
                    raise ValueError('active operational execution required')
                child = row['child_uuid'] if child_uuid is None else child_uuid
                self.db.execute('UPDATE operational SET phase=?,child_uuid=? '
                                'WHERE robot=? AND id=?',
                                (phase, child, self.robot_id, execution_id))
                self.db.execute('INSERT INTO operational_events VALUES (?,?,?,?)',
                                (self.robot_id, execution_id, phase, child))
                self.db.execute('COMMIT')
            except Exception:
                self.db.execute('ROLLBACK')
                raise

    def confirmed_load(self, execution):
        """Read the successful cargo check for this exact task, assignment and transfer."""
        with self.lock:
            row = self.db.execute(
                """SELECT result FROM operational
                   WHERE robot=? AND phase='SUCCEEDED'
                     AND json_extract(request, '$.execution.operation')='CONFIRM_LOAD'
                     AND json_extract(request, '$.execution.task_id')=?
                     AND json_extract(request, '$.execution.task_revision')=?
                     AND json_extract(request, '$.execution.assignment_id')=?
                     AND json_extract(request, '$.execution.assignment_generation')=?
                     AND json_extract(request, '$.execution.transfer_id')=?
                   ORDER BY rowid DESC LIMIT 1""",
                (self.robot_id, execution.task_id, execution.task_revision,
                 execution.assignment_id, execution.assignment_generation,
                 execution.transfer_id)).fetchone()
            return None if row is None else json.loads(row[0]).get('load_state')

    def finish(self, execution_id, phase, result):
        """최종 결과를 한 번만 저장하고 미확정이면 새 작업 차단도 함께 기록합니다."""
        with self.lock:
            self.db.execute('BEGIN IMMEDIATE')
            try:
                row = self.lookup(execution_id)
                if row is None:
                    raise ValueError('execution was not recorded')
                if row['result'] is not None:
                    self.db.execute('COMMIT')
                    return row['result']
                self.db.execute('UPDATE operational SET result=?,phase=?,recovery_hold=? '
                                'WHERE robot=? AND id=?',
                                (json.dumps(result), phase, int(result['status']['outcome'] == 5),
                                 self.robot_id, execution_id))
                self.db.execute('COMMIT')
                return result
            except Exception:
                self.db.execute('ROLLBACK')
                raise

    def close(self):
        """원장을 닫고 이 프로세스의 단일 생산자 잠금을 반환합니다."""
        with self.lock:
            self.db.close()
            self.owner.close()
