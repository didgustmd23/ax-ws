"""A3 assignment responses require both the persisted assignment and a fresh D2 snapshot."""

import json
from pathlib import Path
import sqlite3
import sys
import tempfile
import time

from ax_interfaces.msg import AssignmentCheckRequest, AssignmentCheckResponse
from ax_interfaces.msg import GroupTaskList, GroupTaskStatus
import rclpy
from rclpy.clock import ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ax_d4'))
from ax_d4.assignment_checks import AssignmentChecks


def test_assignment_checks_require_current_persisted_assignment():
    with tempfile.TemporaryDirectory() as workspace:
        path = Path(workspace) / 'tasks.sqlite'
        row = {
            'spec': {'task_id': 'task-1', 'team_id': 'team_1', 'task_revision': 1},
            'task_state': GroupTaskStatus.RUNNING, 'mode': 'DEVELOPMENT_MIXED',
            'assignment': {'assignment_id': 'asg-1', 'assignment_generation': 4,
                           'manipulator_robot_id': 'robot_1', 'transporter_robot_id': 'robot_2'},
        }
        with sqlite3.connect(path) as db:
            db.execute('CREATE TABLE tasks(state_json TEXT NOT NULL)')
            db.execute('INSERT INTO tasks VALUES (?)', (json.dumps(row),))
        topic = '/ax/dev/d2/assignment_probe'
        rclpy.init(args=['--ros-args', '-p', f'd2_store_path:={path}',
                         '-p', f'fleet_tasks_topic:={topic}', '-p', 'fleet_tasks_source:=probe_d2',
                         '-p', 'allow_sim_development:=true', '-p',
                         'd4_assignment_checks:use_sim_time:=true'])
        node = AssignmentChecks()
        peer = rclpy.create_node('assignment_probe_peer')
        listener = SingleThreadedExecutor()
        listener.add_node(node)
        listener.add_node(peer)
        prefix = '/ax/robot_1/executor/assignment_check'
        seen = []
        peer.create_subscription(AssignmentCheckResponse, prefix + '/response', seen.append, 50)
        requests = peer.create_publisher(AssignmentCheckRequest, prefix + '/request', 50)
        snapshot_pub = peer.create_publisher(
            GroupTaskList, topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        clock = node.get_clock()
        clock.set_ros_time_override(rclpy.time.Time(seconds=10, clock_type=ClockType.ROS_TIME))
        request = AssignmentCheckRequest(robot_id='robot_1', assignment_id='asg-1',
                                         assignment_generation=4, a_session_id='a3-session')

        def spin_until(predicate):
            deadline = time.monotonic() + 4.
            while not predicate() and time.monotonic() < deadline:
                listener.spin_once(timeout_sec=0.05)
            assert predicate()

        def check(identifier, valid):
            request.request_id = identifier
            requests.publish(request)
            spin_until(lambda: bool(seen) and seen[-1].request_id == identifier)
            assert seen[-1].valid is valid
            assert seen[-1].validity_s > 0 if valid else seen[-1].validity_s == 0

        try:
            spin_until(lambda: requests.get_subscription_count() > 0
                       and snapshot_pub.get_subscription_count() > 0)
            check('without-snapshot', False)
            snapshot = GroupTaskList(tasks=[GroupTaskStatus(
                task_id='task-1', team_id='team_1', task_revision=1, state=GroupTaskStatus.RUNNING,
                assignment_generation=4, manipulator_robot_id='robot_1',
                transporter_robot_id='robot_2')])
            snapshot.meta.schema_version = snapshot.meta.revision = 1
            snapshot.meta.valid = True
            snapshot.meta.source_id, snapshot.meta.source_session_id = 'probe_d2', 'session'
            snapshot.meta.header.stamp = clock.now().to_msg()
            snapshot_pub.publish(snapshot)
            spin_until(lambda: node.snapshot is not None)
            check('matches', True)
            request.assignment_generation = 3
            check('old-generation', False)
            request.assignment_generation = 4
            row['hold_ids'] = ['hold-1']
            with sqlite3.connect(path) as db:
                db.execute('UPDATE tasks SET state_json=?', (json.dumps(row),))
            check('ledger-hold', False)
            row['hold_ids'] = []
            with sqlite3.connect(path) as db:
                db.execute('UPDATE tasks SET state_json=?', (json.dumps(row),))
                db.execute('INSERT INTO tasks VALUES (?)', (json.dumps(row),))
            check('ambiguous-assignment', False)
            with sqlite3.connect(path) as db:
                db.execute('DELETE FROM tasks WHERE rowid=2')
                row['transfer_state'] = GroupTaskStatus.TRANSFER_LOCKED
                db.execute('UPDATE tasks SET state_json=?', (json.dumps(row),))
            check('unpublished-transfer-change', False)
            row['transfer_state'] = GroupTaskStatus.TRANSFER_UNKNOWN
            with sqlite3.connect(path) as db:
                db.execute('UPDATE tasks SET state_json=?', (json.dumps(row),))
            clock.set_ros_time_override(rclpy.time.Time(seconds=14, clock_type=ClockType.ROS_TIME))
            check('expired-snapshot', False)
        finally:
            listener.shutdown()
            peer.destroy_node()
            node.destroy_node()
            rclpy.try_shutdown()
