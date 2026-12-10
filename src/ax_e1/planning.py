"""Validate central planning drafts offline before E3/D4 integration."""
from graphlib import CycleError, TopologicalSorter
import json
from pathlib import Path

from jsonschema import Draft202012Validator


SCHEMA = json.loads(Path(__file__).with_name('plan_draft.schema.json').read_text(encoding='utf-8'))


def validate_draft(draft, context):
    """Return a validated draft for review. Context comes from an authoritative snapshot adapter."""
    Draft202012Validator(SCHEMA).validate(draft)
    if (type(context.get('snapshot_id')) is not int or context['snapshot_id'] <= 0
            or draft['snapshot_id'] != context['snapshot_id']):
        raise ValueError('Snapshot mismatch')
    if draft['decision'] == 'NO_ACTION':
        return draft
    if context.get('usable') is not True or draft['team_id'] != context['team_id']:
        raise ValueError('Snapshot cannot ground this plan')
    tasks = context['tasks']
    locations = context['locations']
    steps = draft['steps']
    ids = {step['step_key'] for step in steps}
    if len(ids) != len(steps) or set(draft['task_ids']) != {step['task_id'] for step in steps}:
        raise ValueError('Duplicate step key or inconsistent task scope')
    graph = {}
    for step in steps:
        task = tasks.get(step['task_id'])
        if not task or step['object_id'] != task['object_id']:
            raise ValueError('Unknown task or mismatched object')
        role, robot = step['robot_role'], step['robot_id']
        if robot and context['robot_roles'].get(robot) != role:
            raise ValueError('Robot is outside the snapshot role roster')
        assignment = task.get('assignment', {})
        if robot and assignment.get(role) and robot != assignment[role]:
            raise ValueError('An existing assignment cannot be changed through a plan step')
        location = locations.get(step['location_id'])
        if (step['location_id'] and location is None
                or step['operation'] == 'WAIT' and location != 'WAIT'
                or step['operation'] == 'NAVIGATE_TO' and not step['location_id']):
            raise ValueError('Invalid registered location')
        if step['terminal'] and step['on_failure'] != 'FAIL_TERMINATE':
            raise ValueError('Terminal step has a failure successor')
        key = step['step_key']
        deps = set(step['depends_on'])
        if not deps <= ids:
            raise ValueError('Unknown predecessor')
        graph.setdefault(key, set()).update(deps)
        if step['on_failure'] != 'FAIL_TERMINATE':
            if step['on_failure'] not in ids:
                raise ValueError('Unknown failure target')
            graph.setdefault(step['on_failure'], set()).add(key)
        conditions = step['preconditions']
        if len({item['precondition_id'] for item in conditions}) != len(conditions):
            raise ValueError('Duplicate condition ID within a step')
        for item in conditions:
            owner, target = item['condition_owner'], item['robot_id']
            if (item['predicate'] not in context['predicates'].get(owner, ())
                    or (owner == 'D' and target)
                    or (owner != 'D' and target not in context['robot_roles'])):
                raise ValueError('Unregistered condition or invalid condition target')
    leaves = ids - set().union(*graph.values())
    if {step['step_key'] for step in steps if step['terminal']} != leaves:
        raise ValueError('Terminal flags do not match plan endpoints')
    try:
        tuple(TopologicalSorter(graph).static_order())
    except CycleError as error:
        raise ValueError('Cycle across dependencies or failure branches') from error
    return draft
