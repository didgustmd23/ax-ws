"""Describe the exact inputs a prepared Gazebo intake task needs, without modifying D2."""

import argparse
from contextlib import closing
import json
from pathlib import Path
import sqlite3

from ax_fleet_manager import group_model as gm
from ax_fleet_manager.task_store import state_from_dict


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('task_id')
    parser.add_argument('manipulator', choices=('robot_1', 'robot_3'))
    parser.add_argument('transporter', choices=('robot_2', 'robot_4'))
    args = parser.parse_args()
    uri = args.store.resolve(strict=True).as_uri() + '?mode=ro'
    with closing(sqlite3.connect(uri, uri=True)) as connection:
        row = connection.execute('SELECT state_json FROM tasks WHERE task_id = ?',
                                 (args.task_id,)).fetchone()
    if row is None:
        parser.error('Task is absent from the D2 store')
    state = state_from_dict(json.loads(row[0]))
    spec = state.spec
    if (state.task_state != gm.TASK_QUEUED or state.assignment is not None
            or not spec.input_source_id.startswith(('d2_receipt:', 'd2_register:'))):
        parser.error('Task must be an unassigned queued intake')
    record = {key: getattr(spec, key) for key in
              ('root_execution_id', 'task_revision', 'map_revision', 'object_id')}
    record.update(manipulator_robot_id=args.manipulator, transporter_robot_id=args.transporter)
    execution_ids = []
    for step in spec.steps:
        if step.operation not in ('PICK_AND_STOW', 'UNLOAD_AND_PLACE'):
            continue
        ids = {op: gm.make_execution_id(spec.root_execution_id, step.step_key, op, 0)
               for op in (step.operation, 'PICK', 'PLACE')}
        execution_ids.append({'step': step.step_key, 'execution_ids': ids})
    print(json.dumps({'assignment_record': {args.task_id: record}, 'handoff_steps': execution_ids},
                     ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
