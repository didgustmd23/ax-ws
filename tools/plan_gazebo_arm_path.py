"""Generate a Gazebo arm trajectory draft from Cartesian waypoints and a static scene."""

import argparse
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

from arm_geometry import ARM_JOINTS, ArmGeometry, overlap


POSITION_TOLERANCE_M = .002
ORIENTATION_TOLERANCE_RAD = .02
SCREEN_STEP_RAD = .015


def vector(values, size):
    if (not isinstance(values, list) or len(values) != size
            or any(type(value) not in (int, float) or not math.isfinite(value) for value in values)):
        raise ValueError(f'Expected {size} finite numbers')
    return np.array(values, dtype=float)


def pose(data):
    position = vector(data['position'], 3)
    orientation = vector(data['orientation'], 4)
    if not math.isclose(float(np.linalg.norm(orientation)), 1., abs_tol=1e-6):
        raise ValueError('Pose orientation must be a unit quaternion')
    return position, Rotation.from_quat(orientation)


def box(data):
    center, orientation = pose(data)
    half_extents = vector(data['size_xyz_m'], 3) / 2
    if np.any(half_extents <= 0):
        raise ValueError('Scene obstacle dimensions must be positive')
    return center, orientation.as_matrix(), half_extents


def solve_waypoint(arm, target, seed, lower, upper):
    position, orientation = target

    def residual(joints):
        frame = arm.frames(joints)['epick_tcp']
        actual = Rotation.from_matrix(frame[:3, :3])
        return np.r_[frame[:3, 3] - position, .15 * (orientation.inv() * actual).as_rotvec()]

    alternative = (lower + upper) / 2
    solutions = []
    for guess in (seed, alternative):
        result = least_squares(residual, guess, bounds=(lower, upper), max_nfev=120)
        error = residual(result.x)
        if (np.linalg.norm(error[:3]) <= POSITION_TOLERANCE_M
                and np.linalg.norm(error[3:]) / .15 <= ORIENTATION_TOLERANCE_RAD):
            solutions.append(result.x)
    return sorted(solutions, key=lambda value: float(np.linalg.norm(value - seed)))


def screen_scene_path(arm, start, end, obstacles, payload):
    result = arm.screen_path(start, end, step=SCREEN_STEP_RAD)
    if not result['allowed']:
        return result
    for fraction in np.linspace(0, 1, result['samples']):
        frames = arm.frames(start + fraction * (end - start))
        shapes = []
        for name, offset, half in arm.shapes:
            transform = frames[name] @ offset
            shapes.append((name, (transform[:3, 3], transform[:3, :3], half)))
        if payload is not None:
            center, rotation, half = payload
            tcp = frames['epick_tcp']
            axes = tcp[:3, :3] @ rotation
            position = tcp[:3, 3] + tcp[:3, :3] @ center
            carried = (position, axes, half)
            for name, shape in shapes:
                if arm.groups[name] != arm.groups['epick_tcp'] and overlap(carried, shape):
                    return {'allowed': False, 'reason': 'PAYLOAD_LINK_OVERLAP', 'link': name}
            shapes.append(('payload', carried))
        for name, shape in shapes:
            center, axes, extents = shape
            half = np.abs(axes) @ extents
            nearby = np.flatnonzero(np.all(center + half >= obstacles.lower, axis=1)
                                    & np.all(center - half <= obstacles.upper, axis=1))
            for index in nearby:
                obstacle_id, obstacle, is_floor = obstacles.entries[index]
                if is_floor and 'wheel' in name:
                    floor_center, floor_axes, floor_half = obstacle
                    if floor_axes[2, 2] > .999:
                        floor_top = floor_center[2] + np.abs(floor_axes[2]) @ floor_half
                        if center[2] - half[2] >= floor_top - .002:
                            continue
                if overlap(shape, obstacle):
                    return {'allowed': False, 'reason': 'SCENE_OVERLAP',
                            'link': name, 'obstacle': obstacle_id, 'fraction': float(fraction)}
    return result


class SceneBoxes:
    def __init__(self, entries):
        self.entries = entries
        centers = np.array([box_data[0] for _, box_data, _ in entries]).reshape(-1, 3)
        half = np.array([np.abs(axes) @ extents for _, (_, axes, extents), _ in entries]).reshape(-1, 3)
        self.lower, self.upper = centers - half, centers + half


def plan(request):
    if request.get('simulation_only') is not True:
        raise ValueError('This planner requires a Gazebo-only scene')
    base_position, base_rotation = pose(request['base_pose'])
    if base_rotation.as_matrix()[2, 2] < .999:
        raise ValueError('The Gazebo arm model screen requires an upright base')
    frame = request['frame_id']
    if not isinstance(frame, str) or not frame:
        raise ValueError('The scene, base pose and all waypoints need a common frame')
    world_to_base = base_rotation.inv()
    obstacles = []
    named_obstacles = request.get('obstacles', {})
    floor_ids = set()
    scene = request.get('warehouse_scene')
    scene_evidence = None
    if scene is not None:
        from gazebo_arm_scene import warehouse_boxes

        static_and_dynamic, scene_evidence = warehouse_boxes(
            scene['world_file'], scene['map_info_file'], scene['dynamic_models'],
            contact_model=scene.get('contact_model', ''))
        floor_models = {'floor_source', 'floor_destination', 'floor_transfer_corridor'}
        floor_ids = {name for name in static_and_dynamic if name.split('/', 1)[0] in floor_models}
        if frame != 'map':
            frame_position, frame_rotation = pose(request['map_pose_of_scene_frame'])
            to_scene = frame_rotation.inv()
            for obstacle in static_and_dynamic.values():
                center, rotation = pose(obstacle)
                obstacle['position'] = to_scene.apply(center - frame_position).tolist()
                obstacle['orientation'] = (to_scene * rotation).as_quat().tolist()
        if static_and_dynamic.keys() & named_obstacles.keys():
            raise ValueError('Supplied obstacles overlap the warehouse collision identifiers')
        named_obstacles = {**static_and_dynamic, **named_obstacles}
    elif 'obstacles' not in request:
        raise ValueError('Specify scene obstacles explicitly or provide the warehouse scene')
    for name, data in named_obstacles.items():
        center, axes, half = box(data)
        obstacles.append((name, (world_to_base.apply(center - base_position),
                                 world_to_base.as_matrix() @ axes, half), name in floor_ids))
    obstacles = SceneBoxes(obstacles)
    arm = ArmGeometry()
    model_share = Path(get_package_share_directory('ax_description'))
    limits = yaml.safe_load((model_share / 'config/arm_joint_limits.yaml').read_text(encoding='utf-8'))
    limits = limits['joint_limits']
    lower, upper = (np.array(values) for values in zip(*(arm.limits[name] for name in ARM_JOINTS)))
    max_velocity = np.array([limits[name]['max_velocity'] for name in ARM_JOINTS])
    max_acceleration = np.array([limits[name]['max_acceleration'] for name in ARM_JOINTS])
    start = vector(request['start_positions'], len(ARM_JOINTS))
    if np.any(start < lower) or np.any(start > upper):
        raise ValueError('Starting configuration exceeds the model joint limits')
    previous = start
    elapsed = 0
    points, screening = [], []
    payload = box(request['tcp_payload']) if 'tcp_payload' in request else None
    waypoints = request['waypoints']
    if not isinstance(waypoints, list) or not 1 <= len(waypoints) <= 24:
        raise ValueError('Specify between 1 and 24 Cartesian waypoints')
    for index, waypoint in enumerate(waypoints):
        position, orientation = pose(waypoint)
        carrying = waypoint.get('carrying', False)
        if type(carrying) is not bool or (carrying and payload is None):
            raise ValueError('Carrying segments need the TCP-relative payload collision box')
        target = world_to_base.apply(position - base_position), world_to_base * orientation
        rejection = {'reason': 'IK_UNREACHABLE'}
        for joints in solve_waypoint(arm, target, previous, lower, upper):
            result = screen_scene_path(arm, previous, joints, obstacles, payload if carrying else None)
            if result['allowed']:
                break
            rejection = result
        else:
            raise ValueError(f'Waypoint {index} rejected: {rejection}')
        change = np.abs(joints - previous)
        # Rest-to-rest cubic interpolation, with margin for the controller limits.
        duration = max(.25, float(np.max(1.5 * change / max_velocity)),
                       float(np.max(np.sqrt(6. * change / max_acceleration))))
        elapsed += math.ceil(1.2 * duration * 1000)
        if elapsed > 60_000:
            raise ValueError('Trajectory exceeds the C4 catalog duration limit')
        points.append({'time_ms': elapsed, 'positions': joints.tolist(), 'velocities': [0.] * len(ARM_JOINTS)})
        screening.append({'waypoint': index, **result})
        previous = joints
    return {'simulation_only': True, 'approved': False, 'frame_id': frame,
            'joint_names': ARM_JOINTS, 'start_positions': start.tolist(),
            'points': points, 'screening': screening, 'scene_evidence': scene_evidence}


def plan_candidate(request):
    """Plan the move to contact and the separate move after the tool changes state."""
    candidate = request.get('candidate')
    snapshot = request.get('candidate_snapshot')
    if snapshot is not None:
        if candidate is not None:
            raise ValueError('Specify one source of C3 candidate evidence')
        match = []
        for candidate_set in snapshot['candidate_sets']:
            if (candidate_set['robot_id'] != request['robot_id']
                    or candidate_set['object_id'] != request['execution']['object_id']
                    or candidate_set['scene_revision'] != request['scene_revision']
                    or candidate_set['constraint_version'] != request['constraint_version']
                    or not candidate_set['meta']['valid']
                    or candidate_set['meta']['source_id'] != 'c3_candidate_publisher'):
                continue
            match.extend(item for item in candidate_set['candidates']
                         if item['candidate_id'] == request['candidate_id'])
        if len(match) != 1:
            raise ValueError('Expected one matching C3 candidate in the supplied scene revision')
        candidate = match[0]
    if (not isinstance(candidate, dict) or candidate.get('reachable') is not True
            or candidate.get('collision_free') is not True
            or not candidate.get('candidate_id')):
        raise ValueError('A current checked C3 candidate is required')
    if 'waypoints' in request:
        raise ValueError('Specify a C3 candidate or explicit waypoints')
    operation = request['execution']['operation']
    stamped = candidate['tool_target']
    if stamped['header']['frame_id'] != request['frame_id']:
        raise ValueError('C3 candidate and planning scene must use the same frame')
    target = {'position': [stamped['pose']['position'][axis] for axis in 'xyz'],
              'orientation': [stamped['pose']['orientation'][axis] for axis in 'xyzw']}
    position, rotation = pose(target)
    outward = -rotation.as_matrix()[:, 2]
    distances = vector([request['approach_m'], request['retreat_m']], 2)
    if np.any(distances <= 0):
        raise ValueError('C3 approach and retreat distances must be positive')
    approach, retreat = ({**target, 'position': (position + outward * distance).tolist()}
                         for distance in distances)
    carrying = operation == 'PLACE'
    return plan_execution({**request, 'waypoints': [dict(approach, carrying=carrying),
                                                   dict(target, carrying=carrying)],
                           'post_contact_waypoints': [dict(retreat, carrying=not carrying)]},
                          candidate_id=candidate['candidate_id'])


def plan_execution(request, *, candidate_id=None):
    execution = request['execution']
    operation, identifier, object_id = (execution[key] for key in ('operation', 'execution_id', 'object_id'))
    if operation not in ('PICK', 'PLACE') or not identifier or not object_id:
        raise ValueError('A C4 operation, execution ID and object ID are required')
    before, after = request['waypoints'], request['post_contact_waypoints']
    carrying = operation == 'PLACE'
    if (not before or not after or any(point.get('carrying', False) is not carrying for point in before)
            or any(point.get('carrying', False) is carrying for point in after)):
        raise ValueError('PICK and PLACE must screen the carried object on the corresponding segment')
    contact = plan(request)
    after_contact = plan({**request, 'start_positions': contact['points'][-1]['positions'],
                          'waypoints': after})
    target = {key: before[-1][key] for key in ('position', 'orientation')}
    target['frame_id'] = request['frame_id']
    anchor = request.get('base_anchor')
    if anchor is None and request['frame_id'] == 'map':
        anchor = dict(request['base_pose'], frame_id='map')
    if anchor is not None:
        if anchor['frame_id'] != 'map':
            raise ValueError('A C4 base anchor must use the map frame')
        pose(anchor)
    peer = request.get('peer_anchor')
    if peer is not None:
        if peer.get('frame_id') != 'map' or not peer.get('robot_id'):
            raise ValueError('Peer anchor requires a robot and its map pose')
        pose(peer)
    return {
        'simulation_only': True,
        'approved': False,
        'candidate_id': candidate_id,
        'executions': {identifier: {'object_id': object_id, 'operation': operation,
                                   'target': target,
                                   **({'base_anchor': anchor} if anchor is not None else {}),
                                   **({'peer_anchor': peer} if peer is not None else {}),
                                   **{name: contact[name] for name in ('joint_names', 'start_positions', 'points')},
                                   'post_contact': {name: after_contact[name]
                                                    for name in ('start_positions', 'points')}}},
        'post_contact_screening': after_contact['screening'],
        'screening': contact['screening'],
        'scene_evidence': contact['scene_evidence'],
    }


def plan_geometry_draft(request):
    """Screen an explicitly unverified C3 geometry draft against the captured scene."""
    draft = request['candidate_geometry_draft']
    if (draft.get('simulation_only') is not True or draft.get('approved') is not False
            or request['execution']['operation'] != 'PICK'):
        raise ValueError('Expected an unapproved Gazebo PICK geometry draft')
    geometry, capture = draft['plan'], request['scene_capture']
    stamp = draft['stamp_ns']
    if (geometry['reason'] != 'UNSCREENED_GEOMETRY_DRAFT' or type(stamp) is not int or stamp <= 0
            or abs(capture['gazebo_stamp_ns'] - stamp) > 200_000_000
            or geometry['robot_id'] != request['robot_id'] or capture['robot_id'] != request['robot_id']
            or geometry['object_id'] != request['execution']['object_id']
            or geometry['frame_id'] != request['frame_id']):
        raise ValueError('C3 draft does not match the synchronized capture and task')
    selection = request.get('candidate_id')
    candidates = [candidate for candidate in geometry['candidates']
                  if not selection or candidate['candidate_id'] == selection]
    attempts = []
    for candidate in candidates:
        if candidate.get('reachable') is not False or candidate.get('collision_free') is not False:
            raise ValueError('Geometry draft must not claim reachability or collision evidence')
        try:
            planned = plan_execution({**request, 'waypoints': [candidate['approach'], candidate['target']],
                                      'post_contact_waypoints': [dict(candidate['retreat'], carrying=True)]},
                                     candidate_id=candidate['candidate_id'])
            planned['geometry_evidence'] = {
                'observation_id': draft['observation_id'], 'stamp_ns': stamp,
                'scene_revision': geometry['scene_revision'],
                'constraint_version': geometry['constraint_version'],
                'candidate_id': candidate['candidate_id'],
                'path_frame_id': geometry['frame_id'],
                'verification_state': 'SAMPLED_SIMULATION_DRAFT',
                **{name: candidate[name] for name in ('approach', 'target', 'retreat')},
            }
            return planned
        except ValueError as error:
            attempts.append(f'{candidate["candidate_id"]}: {error}')
    raise ValueError(f'No geometry draft candidate passed screening: {attempts}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('request', type=Path)
    args = parser.parse_args()
    request = json.loads(args.request.read_text(encoding='utf-8'))
    if 'candidate_geometry_draft' in request:
        result = plan_geometry_draft(request)
    elif {'candidate', 'candidate_snapshot'} & request.keys():
        result = plan_candidate(request)
    elif 'execution' in request:
        result = plan_execution(request)
    else:
        result = plan(request)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
