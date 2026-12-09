"""Publish a verified Gazebo handoff bundle to the local development consumers."""

import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile


def _read(path):
    limit = 2 * 1024 * 1024
    with path.open('rb') as stream:
        raw = stream.read(limit + 1)
    if len(raw) > limit:
        raise ValueError(f'Bundle file exceeds its byte limit: {path}')
    value = json.loads(raw)
    if not isinstance(value, dict):
        raise ValueError(f'Bundle file must contain an object: {path}')
    return raw, value


def _merge(current, additions):
    if not isinstance(additions, dict):
        raise ValueError('Expected a dictionary keyed by execution or task ID')
    for identifier, item in additions.items():
        if not identifier or not isinstance(item, dict):
            raise ValueError('Empty identifier or malformed bundle item')
        if identifier in current and current[identifier] != item:
            raise ValueError(f'Published entry cannot be replaced: {identifier}')
    return {**current, **additions}


@contextmanager
def _staged(path, value, limit):
    raw = (json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n').encode('utf-8')
    if len(raw) > limit:
        raise ValueError(f'Updated bundle exceeds the runtime byte limit: {path}')
    temporary = None
    try:
        with NamedTemporaryFile(mode='wb', dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        yield temporary
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _observed_successes(capture_path, expected_hash):
    digest = hashlib.sha256()
    attempts = {}
    completed = set()
    conflicts = set()
    with capture_path.open('rb') as stream:
        for raw in stream:
            digest.update(raw)
            event = json.loads(raw)
            key = event.get('robot'), event.get('goal_uuid')
            if not all(key):
                continue
            if event.get('kind') == 'c4_attempt':
                execution = event.get('execution_id')
                if execution:
                    if key in attempts and attempts[key] != execution:
                        conflicts.add(key)
                    attempts[key] = execution
            elif event.get('kind') == 'c4':
                if event.get('status') == 4:
                    completed.add(key)
                elif event.get('status') in (5, 6):
                    conflicts.add(key)
    if digest.hexdigest() != expected_hash:
        raise ValueError('Independent K0 recording does not match the verification record')
    return {attempts[key] for key in completed.intersection(attempts) - conflicts}


def publish(draft_file, verification_file, capture_file, directory):
    raw, draft = _read(draft_file)
    _, verification = _read(verification_file)
    catalog = draft['c4_trajectory_catalog']
    if (draft.get('simulation_only') is not True or catalog.get('approved') is not False
            or verification.get('scope') != 'gazebo'
            or verification.get('draft_sha256') != hashlib.sha256(raw).hexdigest()
            or verification.get('result') != 'VERIFIED'
            or not isinstance(verification.get('evidence_id'), str) or not verification['evidence_id'].strip()):
        raise ValueError('Expected independent Gazebo verification linked to the exact unapproved draft')
    entries = catalog['executions']
    grants = {child for item in draft['a3_goal_inputs'].values()
              for budget in item['budgets'] for child in budget['allowed_execution_ids']}
    permitted = verification['verified_execution_ids']
    if (not isinstance(permitted, list) or len(permitted) != len(set(permitted))
            or set(entries) != set(permitted) or not set(entries) <= grants
            or len(entries) != 4 or len(draft['assignment_record']) != 1 or len(draft['a3_goal_inputs']) != 2):
        raise ValueError('Verification, C4 trajectories and the prepared A3 task are inconsistent')
    if not set(entries) <= _observed_successes(capture_file, verification.get('k0_sha256')):
        raise ValueError('K0 did not independently observe all four successful C4 executions')
    directory.mkdir(parents=True, exist_ok=True)
    assignments_path = directory / 'assignments.json'
    goals_path = directory / 'a3-inputs.json'
    trajectories_path = directory / 'trajectories.json'
    with (directory / '.bundle.lock').open('a+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        assignments = _read(assignments_path)[1] if assignments_path.exists() else {}
        goals = _read(goals_path)[1] if goals_path.exists() else {}
        trajectories = _read(trajectories_path)[1] if trajectories_path.exists() else {
            'approved': True, 'executions': {}}
        if trajectories.get('approved') is not True:
            raise ValueError('Destination catalog must already be a verified development catalog')
        updated = (
            (trajectories_path, {**trajectories, 'executions': _merge(trajectories['executions'], entries)},
             512 * 1024),
            (goals_path, _merge(goals, draft['a3_goal_inputs']), 256 * 1024),
            (assignments_path, _merge(assignments, draft['assignment_record']), 256 * 1024),
        )
        # Publish the assignment after its prerequisites have been prepared and published.
        with (_staged(*updated[0]) as trajectory_file,
              _staged(*updated[1]) as goals_file,
              _staged(*updated[2]) as assignments_file):
            trajectory_file.replace(trajectories_path)
            goals_file.replace(goals_path)
            assignments_file.replace(assignments_path)
    return {'intake_assignments_file': str(assignments_path), 'a3_goal_inputs_file': str(goals_path),
            'c4_verified_trajectories_file': str(trajectories_path),
            'gazebo_verification_evidence': verification['evidence_id']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('draft', type=Path)
    parser.add_argument('verification', type=Path)
    parser.add_argument('capture', type=Path, help='Independent K0 JSONL capture')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    print(json.dumps(publish(args.draft, args.verification, args.capture, args.output.resolve()), indent=2))


if __name__ == '__main__':
    main()
