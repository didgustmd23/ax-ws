"""Resolve an explicitly verified arm trajectory for an exact manipulation target."""

import json
import math
from dataclasses import dataclass
from pathlib import Path
import re
from threading import Lock

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def _vector(raw, size):
    if (not isinstance(raw, list) or len(raw) != size
            or not all(type(value) in (int, float) and math.isfinite(value) for value in raw)):
        raise ValueError('invalid trajectory vector')
    return [float(value) for value in raw]


def _segment(entry, joints):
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
    if not trajectory.points:
        raise ValueError('verified trajectory segment is empty')
    return start, trajectory


@dataclass(frozen=True)
class VerifiedTrajectory:
    approach: tuple
    retreat: tuple | None
    base_anchor: tuple | None
    peer_anchor: tuple | None


def _anchor(data):
    anchor = (_vector(data['position'], 3), _vector(data['orientation'], 4))
    if data.get('frame_id') != 'map' or not math.isclose(math.hypot(*anchor[1]), 1., abs_tol=1e-6):
        raise ValueError('base anchor needs a map-frame pose and a unit quaternion')
    return anchor


class TrajectoryCatalog:
    def __init__(self, path, reload=False):
        self.file = Path(path) if path else None
        self.reload = reload and self.file is not None
        self.lock = Lock() if self.reload else None
        self.version = self._file_version() if self.reload else None
        self.entries = self._read() if self.file else {}

    def _file_version(self):
        info = self.file.stat()
        return info.st_ino, info.st_size, info.st_mtime_ns

    def _read(self):
        with self.file.open('rb') as stream:
            raw = stream.read(512 * 1024 + 1)
        if len(raw) > 512 * 1024:
            raise ValueError('trajectory catalog too large')
        values = json.loads(raw)
        if (not isinstance(values, dict) or values.get('approved') is not True
                or not isinstance(values.get('executions'), dict)):
            raise ValueError('approved trajectory catalog required')
        entries = {}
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
            approach = _segment(entry, joints)
            retreat = None
            if 'post_contact' in entry:
                retreat = _segment(entry['post_contact'], joints)
                endpoint = approach[1].points[-1]
                if (math.dist(retreat[0], endpoint.positions) > 1e-6
                        or len(endpoint.velocities) != len(joints)
                        or any(abs(speed) > 1e-6 for speed in endpoint.velocities)):
                    raise ValueError('retreat must start at the stopped contact configuration')
            anchor = None
            if 'base_anchor' in entry:
                anchor = _anchor(entry['base_anchor'])
            peer = None
            if 'peer_anchor' in entry:
                config = entry['peer_anchor']
                robot = config['robot_id']
                if not isinstance(robot, str) or not re.fullmatch(r'[a-z][a-z0-9_]{0,63}', robot):
                    raise ValueError('peer anchor needs a valid robot ID')
                peer = (robot, _anchor(config))
            if (not execution or not entry['object_id']
                    or entry['operation'] not in ('PICK', 'PLACE') or not match['frame_id']):
                raise ValueError('incomplete verified trajectory entry')
            entries[execution] = (entry['object_id'], entry['operation'], match['frame_id'],
                                  target, VerifiedTrajectory(approach, retreat, anchor, peer))
        return entries

    def _entry(self, execution_id):
        if not self.reload:
            return self.entries.get(execution_id)
        with self.lock:
            try:
                version = self._file_version()
                if version != self.version:
                    entries = self._read()
                    if any(entries.get(key) != value for key, value in self.entries.items()):
                        return None
                    self.entries, self.version = entries, version
            except (OSError, ValueError, TypeError, KeyError, AttributeError):
                return None
            return self.entries.get(execution_id)

    def resolve_plan(self, request):
        ref, pose = request.execution, request.target_pose
        entry = self._entry(ref.execution_id)
        if entry is None:
            return None
        object_id, operation, frame, target, plan = entry
        if (request.object_id, ref.operation, pose.header.frame_id) != (object_id, operation, frame):
            return None
        p, q = pose.pose.position, pose.pose.orientation
        position, orientation = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        if (not all(math.isfinite(value) for value in (*position, *orientation))
                or math.dist(position, target[0]) > 1e-6
                or min(math.dist(orientation, target[1]),
                       math.dist(orientation, [-value for value in target[1]])) > 1e-6):
            return None
        return plan

    def resolve(self, request):
        plan = self.resolve_plan(request)
        return plan.approach if plan else None
