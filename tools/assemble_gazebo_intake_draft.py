"""Assemble read-only preparation data for a single Gazebo intake task."""

import argparse
import json
from pathlib import Path

from ax_fleet_manager.execution_ids import make_execution_id
from plan_gazebo_arm_path import plan_candidate, plan_execution, plan_geometry_draft


LOCAL_GROUPS = (
    ('load_pick_and_stow', 'PICK_AND_STOW'),
    ('unload_place', 'UNLOAD_AND_PLACE'),
)


def _pose_stamped(target, stamp_ns):
    seconds, nanos = divmod(stamp_ns, 10**9)
    return {'header': {'frame_id': target['frame_id'], 'stamp': {'sec': seconds, 'nanosec': nanos}},
            'pose': {'position': dict(zip('xyz', target['position'])),
                     'orientation': dict(zip('xyzw', target['orientation']))}}


def _execution_inputs(request, assignment, operation, execution_id):
    if (request.get('simulation_only') is not True
            or request.get('robot_id') != assignment['manipulator_robot_id']
            or request.get('execution') != {'execution_id': execution_id, 'operation': operation,
                                            'object_id': assignment['object_id']}):
        raise ValueError(f'Planning input does not belong to the assigned {operation} execution')
    stamp_ns = request.get('target_stamp_ns')
    if 'candidate_geometry_draft' in request:
        stamp_ns = request['candidate_geometry_draft']['stamp_ns']
    candidates = request.get('candidate_snapshot')
    if candidates is not None:
        found = [item['tool_target']['header']['stamp'] for group in candidates['candidate_sets']
                 if group['object_id'] == assignment['object_id'] and group['robot_id'] == request['robot_id']
                 and group['scene_revision'] == request['scene_revision']
                 and group['constraint_version'] == request['constraint_version']
                 for item in group['candidates'] if item['candidate_id'] == request['candidate_id']]
        if len(found) != 1:
            raise ValueError('Expected one observation stamp for the selected C3 target')
        observed_stamp = found[0]['sec'] * 10**9 + found[0]['nanosec']
        if stamp_ns is not None and stamp_ns != observed_stamp:
            raise ValueError('Prepared stamp differs from the candidate stamp')
        stamp_ns = observed_stamp
    if type(stamp_ns) is not int or stamp_ns <= 0:
        raise ValueError('Exact ROS target stamp required')
    if 'candidate_geometry_draft' in request:
        result = plan_geometry_draft(request)
    elif {'candidate', 'candidate_snapshot'} & request.keys():
        result = plan_candidate(request)
    else:
        result = plan_execution(request)
    return result, stamp_ns


def assemble(task, planning_inputs, grants):
    assignments = task['assignment_record']
    if len(assignments) != 1:
        raise ValueError('An intake draft describes one queued task')
    assignment = next(iter(assignments.values()))
    root = assignment['root_execution_id']
    poses, entries, records = {}, {}, {}
    for step, operation in LOCAL_GROUPS:
        parent = make_execution_id(root, step, operation, 0)
        local_input = {'budgets': []}
        for stage, pose_field in (('PICK', 'pick_pose'), ('PLACE', 'place_pose')):
            child = make_execution_id(root, step, stage, 0)
            grant = grants[child]
            if (grant.get('kind') != 'GRASP_ATTEMPT' or not grant.get('budget_grant_id')
                    or child not in grant.get('allowed_execution_ids', [])
                    or type(grant.get('granted_attempts')) is not int or grant['granted_attempts'] < 1):
                raise ValueError(f'No supplied grant for C4 execution {child}')
            result, stamp = _execution_inputs(planning_inputs[child], assignment, stage, child)
            entry = result['executions'][child]
            on_cargo = (step == 'load_pick_and_stow' and stage == 'PLACE'
                        or step == 'unload_place' and stage == 'PICK')
            expected_frame = f'{assignment["transporter_robot_id"]}/cargo_link' if on_cargo else 'map'
            if (entry['target']['frame_id'] != expected_frame or 'base_anchor' not in entry
                    or entry.get('peer_anchor', {}).get('robot_id') != assignment['transporter_robot_id']):
                raise ValueError('A3 requires the assigned cargo frame and both verified map-frame anchors')
            local_input[pose_field] = _pose_stamped(entry['target'], stamp)
            local_input['budgets'].append(grant)
            entries[child] = entry
            records[child] = {key: result[key] for key in
                              ('candidate_id', 'screening', 'post_contact_screening', 'scene_evidence')}
            if 'geometry_evidence' in result:
                records[child]['geometry_evidence'] = result['geometry_evidence']
        poses[parent] = local_input
    return {'simulation_only': True, 'assignment_record': assignments,
            'a3_goal_inputs': poses, 'c4_trajectory_catalog': {'approved': False, 'executions': entries},
            'screening': records}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('task', type=Path, help='JSON from describe_intake_handoff.py')
    parser.add_argument('planning_inputs', type=Path, help='Planning request by C4 child execution ID')
    parser.add_argument('grants', type=Path, help='Already-issued budget grant by C4 child execution ID')
    args = parser.parse_args()
    typed_inputs = [json.loads(path.read_text(encoding='utf-8'))
                    for path in (args.task, args.planning_inputs, args.grants)]
    print(json.dumps(assemble(*typed_inputs), ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
