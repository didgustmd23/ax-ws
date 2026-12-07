"""Respond to A3 assignment checks from a fresh D2 snapshot and its read-only ledger."""

from contextlib import closing
import json
from pathlib import Path
import sqlite3
from time import CLOCK_BOOTTIME, clock_gettime
from uuid import uuid4

from ax_interfaces.msg import AssignmentCheckRequest, AssignmentCheckResponse
from ax_interfaces.msg import GroupTaskList, GroupTaskStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


def match_assignment(rows, snapshot, request, mode):
    """Require exactly one active robot assignment and the same revision in both sources."""
    if not request.assignment_id or request.assignment_generation <= 0:
        return None
    candidates = []
    for row in rows:
        assignment = row.get('assignment')
        if (row['mode'] != mode or not assignment
                or request.robot_id not in (assignment['manipulator_robot_id'], assignment['transporter_robot_id'])
                or row['task_state'] not in (GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)):
            continue
        candidates.append(row)
    if len(candidates) != 1:
        return None
    row = candidates[0]
    assignment, spec = row['assignment'], row['spec']
    if (assignment['assignment_id'] != request.assignment_id
            or assignment['assignment_generation'] != request.assignment_generation
            or row.get('hold_ids') or row.get('inhibit') or row.get('cancel_requested')
            or row.get('object_isolated')):
        return None
    matching = [task for task in snapshot.tasks
                if (task.task_id == spec['task_id'] and task.team_id == spec['team_id']
                    and task.task_revision == spec['task_revision']
                    and task.assignment_generation == request.assignment_generation
                    and task.manipulator_robot_id == assignment['manipulator_robot_id']
                    and task.transporter_robot_id == assignment['transporter_robot_id']
                    and task.transfer_state == row.get('transfer_state', 0)
                    and task.transfer_id == row.get('transfer_id', '')
                    and task.state == row['task_state'] and not task.hold_ids and not task.deferred)]
    return matching[0] if len(matching) == 1 else None


class AssignmentChecks(Node):
    def __init__(self):
        super().__init__('d4_assignment_checks')
        path = self.declare_parameter('d2_store_path', '').value
        topic = self.declare_parameter('fleet_tasks_topic', '/ax/fleet/tasks').value
        source_id = self.declare_parameter('fleet_tasks_source', '').value
        integration = self.declare_parameter('allow_sim_development', False).value
        robots = self.declare_parameter('robot_ids', ['robot_1', 'robot_2']).value
        if (not path or not robots or len(robots) != len(set(robots))
                or not set(robots) <= {'robot_1', 'robot_2', 'robot_3', 'robot_4'}):
            raise ValueError('a D2 ledger and unique registered robot IDs are required')
        self.mode = 'DEVELOPMENT_MIXED' if integration else 'OPERATIONAL'
        if not source_id or (integration and not (topic.startswith('/ax/dev/') and
                                                    self.get_parameter('use_sim_time').value)):
            raise ValueError('set the exact D2 source ID; development requires a simulation and dev topic')
        if not integration and (topic != '/ax/fleet/tasks' or source_id.startswith('d2_dev_')):
            raise ValueError('operational assignment checks require operational D2 state')
        self.uri = Path(path).resolve(strict=True).as_uri() + '?mode=ro'
        self.session = uuid4().hex
        self.sequence = 0
        self.source_id = source_id
        self.snapshot = None
        self.cursor = None
        self.retired = set()
        self.responses_by_robot = {}
        self.subscriptions_by_robot = []
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GroupTaskList, topic, self.observe, state_qos)
        for robot in robots:
            prefix = f'/ax/{robot}/executor/assignment_check'
            self.responses_by_robot[robot] = self.create_publisher(
                AssignmentCheckResponse, prefix + '/response', 50)
            self.subscriptions_by_robot.append(self.create_subscription(
                AssignmentCheckRequest, prefix + '/request',
                lambda request, expected=robot: self.respond(expected, request), 50))

    @staticmethod
    def stamp_ns(meta):
        stamp = meta.header.stamp
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def observe(self, message):
        meta = message.meta
        if meta.source_id != self.source_id:
            return
        if not (meta.valid and meta.schema_version == 1
                and meta.source_session_id and meta.revision > 0):
            self.snapshot = None
            return
        session, revision, stamp = meta.source_session_id, meta.revision, self.stamp_ns(meta)
        if session in self.retired:
            return
        if self.cursor is not None:
            old_session, old_revision, old_stamp = self.cursor
            if session == old_session and (revision < old_revision or stamp <= old_stamp):
                return
            if session != old_session:
                self.retired.add(old_session)
        self.cursor = session, revision, stamp
        self.snapshot = (message, clock_gettime(CLOCK_BOOTTIME))

    def current_assignment(self, request):
        if self.snapshot is None:
            return None
        snapshot, received = self.snapshot
        now = self.get_clock().now().nanoseconds
        stamp = self.stamp_ns(snapshot.meta)
        if not (0 < stamp <= now and now - stamp < 3_000_000_000
                and 0 <= clock_gettime(CLOCK_BOOTTIME) - received < 3.):
            return None
        try:
            with closing(sqlite3.connect(self.uri, uri=True, timeout=0.1)) as db:
                rows = [json.loads(row[0]) for row in db.execute('SELECT state_json FROM tasks')]
            return match_assignment(rows, snapshot, request, self.mode)
        except (sqlite3.Error, ValueError, TypeError, KeyError):
            return None

    def respond(self, robot, request):
        if not request.request_id or not request.a_session_id or request.robot_id != robot:
            return
        assignment = self.current_assignment(request)
        self.sequence += 1
        self.responses_by_robot[robot].publish(AssignmentCheckResponse(
            request_id=request.request_id, a_session_id=request.a_session_id,
            d_session_id=self.session, sequence=self.sequence,
            assignment_generation=request.assignment_generation,
            valid=assignment is not None, validity_s=1. if assignment is not None else 0.,
            task_state=({GroupTaskStatus.ASSIGNED: 'ASSIGNED',
                         GroupTaskStatus.RUNNING: 'RUNNING'}[assignment.state]
                        if assignment is not None else ''),
            reason_code='' if assignment is not None else 'ASSIGNMENT_STALE'))


def main():
    rclpy.init()
    node = None
    try:
        node = AssignmentChecks()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
