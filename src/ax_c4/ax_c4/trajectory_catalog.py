"""Resolve an explicitly verified arm trajectory for an exact manipulation target."""

import json
import math
from pathlib import Path

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def _vector(raw, size):
    if (not isinstance(raw, list) or len(raw) != size
            or not all(type(value) in (int, float) and math.isfinite(value) for value in raw)):
        raise ValueError('invalid trajectory vector')
    return [float(value) for value in raw]


class TrajectoryCatalog:
    def __init__(self, path):
        self.entries = {}
        if not path:
            return
        file = Path(path)
        if file.stat().st_size > 512 * 1024:
            raise ValueError('trajectory catalog too large')
        values = json.loads(file.read_text(encoding='utf-8'))
        if not isinstance(values, dict) or values.get('approved') is not True:
            raise ValueError('approved trajectory catalog required')
        for execution, entry in values['executions'].items():
            match = entry['target']
            target = (_vector(match['position'], 3), _vector(match['orientation'], 4))
            if not math.isclose(math.hypot(*target[1]), 1., abs_tol=1e-5):
                raise ValueError('non-unit catalog target quaternion')
            joints = entry['joint_names']
            if (not isinstance(joints, list) or not joints
                    or any(not isinstance(name, str) or not name for name in joints)
                    or len(set(joints)) != len(joints)):
                raise ValueError('invalid trajectory joint names')
            size = len(joints)
            start = _vector(entry['start_positions'], size)
            trajectory = JointTrajectory(joint_names=joints)
            elapsed = 0
            for point in entry['points']:
                stamp = point['time_ms']
                if type(stamp) is not int or not elapsed < stamp <= 60_000:
                    raise ValueError('trajectory time must increase in milliseconds')
                elapsed = stamp
                waypoint = JointTrajectoryPoint(
                    positions=_vector(point['positions'], size),
                    velocities=_vector(point['velocities'], size) if 'velocities' in point else [])
                waypoint.time_from_start.sec, remainder = divmod(stamp, 1000)
                waypoint.time_from_start.nanosec = remainder * 1_000_000
                trajectory.points.append(waypoint)
            if (not trajectory.points or not execution or not entry['object_id']
                    or entry['operation'] not in ('PICK', 'PLACE') or not match['frame_id']):
                raise ValueError('incomplete verified trajectory entry')
            self.entries[execution] = (entry['object_id'], entry['operation'], match['frame_id'],
                                       target, start, trajectory)

    def resolve(self, request):
        ref, pose = request.execution, request.target_pose
        entry = self.entries.get(ref.execution_id)
        if entry is None:
            return None
        object_id, operation, frame, target, start, trajectory = entry
        if (request.object_id, ref.operation, pose.header.frame_id) != (object_id, operation, frame):
            return None
        p, q = pose.pose.position, pose.pose.orientation
        position, orientation = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        if (not all(math.isfinite(value) for value in (*position, *orientation))
                or math.dist(position, target[0]) > 1e-6
                or min(math.dist(orientation, target[1]),
                       math.dist(orientation, [-value for value in target[1]])) > 1e-6):
            return None
        return start, trajectory
