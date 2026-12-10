"""Project the live D3 FIFO into explicit Gazebo wait relations for D4 review."""

from collections import defaultdict
from contextlib import closing
from pathlib import Path
import sqlite3
import time

from ax_interfaces.msg import CorridorState

from .w6_deadlock import DeadlockLedger


class DevelopmentWaits:
    def __init__(self, corridor_store, destination, robots):
        self.source = Path(corridor_store).resolve().as_uri() + '?mode=ro'
        self.ledger = DeadlockLedger(destination)
        self.robots = set(robots)

    def sync(self, corridor_snapshot):
        now = time.clock_gettime(time.CLOCK_BOOTTIME)
        if corridor_snapshot is None:
            self.ledger.replace_snapshot({}, now)
            return None
        expected = {row.corridor_id: (row.state, row.owner_robot_id, row.active_grant_id, row.corridor_revision)
                    for row in corridor_snapshot.corridors}
        try:
            with closing(sqlite3.connect(self.source, uri=True, timeout=.05)) as db:
                db.execute('BEGIN')
                current = {identifier: (state, owner, grant, revision)
                           for identifier, state, owner, grant, revision in db.execute(
                               'SELECT id, state, owner, grant_id, revision FROM corridors')}
                waiting = db.execute(
                    'SELECT corridor, robot FROM waiters WHERE deadline > ? ORDER BY corridor, ticket',
                    (now,)).fetchall()
        except sqlite3.Error:
            self.ledger.replace_snapshot({}, now)
            return None
        if current != expected:
            self.ledger.replace_snapshot({}, now)
            return None
        edges = defaultdict(set)
        queue_front = {}
        for corridor, robot in waiting:
            if corridor not in current or robot not in self.robots:
                continue
            state, owner, grant, _ = current[corridor]
            if state in (CorridorState.RESERVED, CorridorState.OCCUPIED):
                if owner in self.robots and owner != robot and grant:
                    edges[robot].add(owner)
            elif state == CorridorState.FREE and not owner and not grant:
                front = queue_front.setdefault(corridor, robot)
                if front != robot:
                    edges[robot].add(front)
        self.ledger.replace_snapshot({robot: next(iter(targets)) for robot, targets in edges.items()
                                      if len(targets) == 1}, now)
        return self.ledger.cycles()
