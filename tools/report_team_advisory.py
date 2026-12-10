#!/usr/bin/env python3
"""Summarize preserved team advisory runs for later E4 evaluation."""

import argparse
from collections import Counter, defaultdict
from contextlib import closing
import json
from pathlib import Path
import sqlite3


def observed_goals(paths):
    result = {}
    for path in paths:
        terminal = defaultdict(set)
        with path.open(encoding='utf-8') as stream:
            for line in stream:
                record = json.loads(line)
                kind, status = record.get('kind'), record.get('status')
                robot, goal = record.get('robot'), record.get('goal_uuid')
                if kind in ('nav2', 'a3', 'c4') and status in (4, 5, 6) and robot and goal:
                    terminal[kind, robot, goal].add(status)
        groups = defaultdict(Counter)
        for (kind, _, _), observed in terminal.items():
            if len(observed) == 1:
                groups[kind][{4: 'succeeded', 5: 'canceled', 6: 'aborted'}[next(iter(observed))]] += 1
            else:
                groups[kind]['conflicting_terminal_statuses'] += 1
        result[str(path)] = dict(groups)
    return result


def task_states(database):
    if not database.is_file():
        return None
    names = ('unspecified', 'queued', 'assigned', 'running', 'completed', 'failed', 'canceled', 'retry_pending')
    counts = Counter()
    with closing(sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True)) as db:
        for (raw,) in db.execute('SELECT state_json FROM tasks'):
            task = json.loads(raw)
            state = task['task_state']
            counts[names[state] if type(state) is int and 0 <= state < len(names) else 'unknown'] += 1
    return dict(counts)


def summarize(directory):
    database = directory / 'advisory.sqlite'
    with closing(sqlite3.connect(database.resolve(strict=True).as_uri() + '?mode=ro', uri=True)) as db:
        decisions = {}
        for table in ('plans', 'proposals'):
            decisions[table] = [
                dict(decision=decision, reason=reason, count=count)
                for decision, reason, count in db.execute(
                    f'SELECT decision, reason, count(*) FROM {table} GROUP BY decision, reason'
                )
            ]
        snapshot = db.execute('SELECT max(id) FROM snapshots').fetchone()[0]
        reasoning = None
        if db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='reasoning'").fetchone():
            reasoning = [dict(agent=agent, model=model, status=state, samples=count,
                              average_last_latency_s=average, maximum_last_latency_s=maximum)
                         for agent, model, state, count, average, maximum in db.execute(
                             'SELECT agent, model, state, count(*), avg(latency_s), max(latency_s) '
                             'FROM reasoning GROUP BY agent, model, state')]
        waits = None
        if db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='wait_cycles'").fetchone():
            waits = [{'snapshot_id': snapshot_id, 'session': session, 'stamp_ns': stamp,
                      'candidate_cycles': json.loads(cycles) if cycles is not None else None}
                     for snapshot_id, session, stamp, cycles in db.execute(
                         'SELECT snapshot_id, session, observed_at_ns, cycles FROM wait_cycles ORDER BY rowid')]
        mode_transitions = None
        if db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='mode_transitions'").fetchone():
            mode_transitions = [
                {'session': session, 'wall_ns': stamp, 'request_id': request, 'mode': mode}
                for session, stamp, request, mode in db.execute(
                    'SELECT session, started_ns, request_id, mode FROM mode_transitions ORDER BY rowid')]
    paths = sorted(directory.glob('k0-*/observations.jsonl'))
    if (directory / 'k0.jsonl').is_file():
        paths.append(directory / 'k0.jsonl')
    configurations = []
    for path in sorted(directory.glob('run-*/configuration.json'), key=lambda item: item.stat().st_mtime_ns):
        configuration = json.loads(path.read_text(encoding='utf-8'))
        configurations.append({'file': str(path), **configuration})
    return dict(run=str(directory.resolve()), last_snapshot_id=snapshot, decisions=decisions,
                reasoning_transitions=reasoning, wait_cycles=waits, agent_modes=mode_transitions,
                ledger_totals_include_restarts=True, configurations=configurations,
                task_states=task_states(directory / 'd2.sqlite'),
                k0_observations=[str(path) for path in paths], observed_action_outcomes=observed_goals(paths))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, nargs='+')
    args = parser.parse_args()
    print(json.dumps([summarize(directory) for directory in args.run], indent=2))


if __name__ == '__main__':
    main()
