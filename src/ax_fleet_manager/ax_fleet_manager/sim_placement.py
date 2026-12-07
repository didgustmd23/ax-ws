"""Verify a named Gazebo object within a registered destination's approved test bounds."""

import json
import math
from pathlib import Path
from threading import Lock
from time import monotonic
from uuid import uuid4

from . import group_model as gm
from .group_events import ObservationReceived


def inside_bounds(position, bounds):
    return all(math.isfinite(value) and lower <= value <= upper
               for value, (lower, upper) in zip(position, bounds))


class SimPlacement:
    def __init__(self, filename, catalog):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node

        config = json.loads(Path(filename).read_text(encoding='utf-8'))
        if (not isinstance(config, dict) or config.get('approved') is not True
                or config.get('map_revision') != catalog.map_revision
                or not isinstance(config.get('locations'), dict)
                or not isinstance(config.get('world'), str) or not config['world']):
            raise ValueError('Gazebo placement configuration requires matching map revision')
        self.locations = {}
        for location_id, zone in config['locations'].items():
            location = catalog.get(location_id)
            bounds = zone.get('bounds_xyz') if isinstance(zone, dict) else None
            if (not isinstance(zone, dict) or location is None
                    or zone.get('location_revision') != location['location_revision']
                    or not isinstance(bounds, list) or len(bounds) != 3
                    or not all(isinstance(axis, list) and len(axis) == 2
                               and all(type(value) in (int, float) and math.isfinite(value)
                                       for value in axis) and axis[0] < axis[1] for axis in bounds)):
                raise ValueError(f'invalid placement bounds or revision for {location_id}')
            self.locations[location_id] = bounds
        self.session = uuid4().hex
        self.lock = Lock()
        self.sample = None
        self.watched = set()
        self.windows = {}
        self.last_ros = 0.
        self.transport = Node()
        self.topic = f'/world/{config["world"]}/dynamic_pose/info'
        if not self.transport.subscribe(Pose_V, self.topic, self.observe):
            raise RuntimeError('Gazebo placement pose subscription failed')

    def observe(self, message):
        received = monotonic()
        with self.lock:
            if self.sample is not None and received - self.sample[1] < 0.05:
                return
            watched = self.watched
        positions = {}
        for item in message.pose:
            if item.name not in watched:
                continue
            point = (item.position.x, item.position.y, item.position.z)
            positions[item.name] = point if item.name not in positions else None
        stamp = message.header.stamp
        with self.lock:
            self.sample = (stamp.sec + stamp.nsec * 1e-9, received, positions)

    def publish(self, runtime, clock):
        states = runtime.states()
        with self.lock:
            self.watched = {state.spec.object_id for state in states
                            if state.task_state not in gm.TERMINAL_TASK_STATES}
            sample = self.sample
        if clock.sim_time_s < self.last_ros:
            self.session = uuid4().hex
            self.windows.clear()
        self.last_ros = clock.sim_time_s
        active = set()
        for state in states:
            spec, assignment = state.spec, state.assignment
            bounds = self.locations.get(spec.destination_location_id)
            if (assignment is None or bounds is None
                    or state.task_state in gm.TERMINAL_TASK_STATES):
                continue
            key = (spec.task_id, spec.task_revision, assignment.assignment_generation)
            active.add(key)
            prior, since, last_stamp, revision = self.windows.get(key, (None, 0., 0., 0))
            fresh = (sample is not None and 0 < sample[0] <= clock.sim_time_s
                     and clock.sim_time_s - sample[0] <= 0.3
                     and 0 <= monotonic() - sample[1] <= 0.3)
            point = sample[2].get(spec.object_id) if fresh else None
            if point is None or not inside_bounds(point, bounds):
                prior, since, last_stamp = None, 0., 0.
            elif sample[0] != last_stamp:
                if (prior is None or not 0 < sample[0] - last_stamp <= 0.3
                        or math.dist(point, prior) > 0.01):
                    prior, since = point, sample[0]
                last_stamp = sample[0]
            valid = prior is not None and last_stamp - since >= 0.5
            revision += 1
            self.windows[key] = (prior, since, last_stamp, revision)
            obs = gm.Observation('PLACEMENT', assignment.manipulator_robot_id, spec.object_id,
                                 int(valid), 'd2_sim_placement', self.session, revision, valid,
                                 sample[0] if fresh else clock.sim_time_s, clock.boottime_s,
                                 gm.PROVENANCE_LIVE)
            runtime.handle(spec.task_id, ObservationReceived(obs))
        self.windows = {key: value for key, value in self.windows.items() if key in active}

    def close(self):
        self.transport.unsubscribe(self.topic)
