#!/usr/bin/env python3
"""Capture ROS execution evidence independently and compare it with expected records."""
import argparse
import json
from pathlib import Path
import sqlite3
import time


def compare(observed, expected):
    missing = []
    contradictions = []
    last_match = {}
    for item in expected:
        stream = (item['kind'], item['robot'], item.get('goal_uuid'), item.get('execution_id'))
        start = last_match.get(stream, -1) + 1
        candidates = (index for index in range(start, len(observed)) if all(
            observed[index].get(key) == value for key, value in item.items()))
        match = next(candidates, None)
        if match is None:
            missing.append(item)
        else:
            last_match[stream] = match
        if item.get('kind') in ('nav2', 'a3', 'c4') and item.get('status') in (4, 5, 6):
            conflicts = [event for event in observed
                         if all(event.get(key) == item.get(key)
                                for key in ('kind', 'robot', 'goal_uuid'))
                         and event.get('status') in (4, 5, 6)
                         and event['status'] != item['status']]
            contradictions.extend(conflicts)
    verdict = 'MATCH'
    if contradictions:
        verdict = 'MISMATCH'
    elif missing:
        verdict = 'INCONCLUSIVE'
    return {'verdict': verdict, 'missing': missing, 'contradictions': contradictions}


def capture(path, robots, duration):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from action_msgs.msg import GoalStatusArray
    from ax_interfaces.action import ManipulateObject
    from ax_interfaces.msg import AttachState, AttemptUsage, LoadState, ToolHoldState
    from rclpy.qos import DurabilityPolicy, QoSProfile

    with path.open('x', encoding='utf-8') as output:
        rclpy.init()
        node = rclpy.create_node('k0_independent_observer')
        durable = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        recorded = set()
        attachment = {}

        def write(**event):
            key = json.dumps(event, sort_keys=True)
            if key not in recorded:
                recorded.add(key)
                output.write(json.dumps(dict(event, wall_ns=time.monotonic_ns())) + '\n')
                output.flush()

        def status(message, robot, kind):
            for item in message.status_list:
                write(kind=kind, robot=robot, goal_uuid=bytes(item.goal_info.goal_id.uuid).hex(),
                      status=item.status)

        def attempts(message, robot):
            goal = bytes(message.goal_id.uuid).hex()
            for item in message.feedback.usage:
                if item.started_at.sec or item.started_at.nanosec:
                    if item.state in (AttemptUsage.STARTED, AttemptUsage.FINISHED, AttemptUsage.UNCERTAIN):
                        write(kind='c4_attempt', robot=robot, goal_uuid=goal,
                              execution_id=item.execution_id, grant_id=item.budget_grant_id,
                              attempt_index=item.attempt_index, attempt_kind=item.kind)

        def attach(message, robot):
            if not message.meta.valid or message.robot_id != robot:
                attachment.pop(robot, None)
                return
            current = (message.meta.source_session_id, message.attached, message.object_id)
            previous = attachment.get(robot)
            attachment[robot] = current
            if previous is not None and previous[0] == current[0] and previous[1] != current[1]:
                write(kind='attach_transition', robot=robot, source_session_id=current[0],
                      revision=message.meta.revision, attached=current[1],
                      object_id=current[2] if current[1] else previous[2])

        def manipulation_state(message, robot, kind, **evidence):
            if message.robot_id == robot:
                write(kind=kind, robot=robot, object_id=message.object_id, state=message.state,
                      source_id=message.meta.source_id, source_session_id=message.meta.source_session_id,
                      revision=message.meta.revision, valid=message.meta.valid, **evidence)

        for robot in robots:
            root = f'/ax/{robot}'
            for kind, action in (('nav2', '/navigate_to_pose'),
                                 ('a3', '/executor/execute_local_task'),
                                 ('c4', '/manipulation/execute')):
                node.create_subscription(GoalStatusArray, root + action + '/_action/status',
                                         lambda msg, r=robot, k=kind: status(msg, r, k), durable)
            node.create_subscription(ManipulateObject.Impl.FeedbackMessage,
                                     root + '/manipulation/execute/_action/feedback',
                                     lambda msg, r=robot: attempts(msg, r), 20)
            node.create_subscription(AttachState, root + '/manipulation/attach_state',
                                     lambda msg, r=robot: attach(msg, r), durable)
            node.create_subscription(ToolHoldState, root + '/manipulation/hold_state',
                                     lambda msg, r=robot: manipulation_state(
                                         msg, r, 'tool_hold', evidence=msg.evidence), durable)
            node.create_subscription(LoadState, root + '/load/state',
                                     lambda msg, r=robot: manipulation_state(
                                         msg, r, 'cargo_load', source=msg.source,
                                         contact=msg.contact, in_zone=msg.in_zone), durable)
        try:
            until = time.monotonic() + duration
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=min(.1, max(0., until - time.monotonic())))
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


def d1_expectations(paths):
    status_codes = {'ARRIVED': 4, 'CANCELED': 5, 'ABORTED': 6}
    expected = []
    for path in paths:
        uri = path.resolve(strict=True).as_uri() + '?mode=ro'
        db = sqlite3.connect(uri, uri=True)
        try:
            for robot, goal, state in db.execute(
                "SELECT robot, goal_uuid, state FROM executions "
                "WHERE state IN ('ARRIVED','CANCELED','ABORTED') ORDER BY rowid"
            ):
                expected.append(dict(kind='nav2', robot=robot, goal_uuid=goal,
                                     status=status_codes[state]))
        finally:
            db.close()
    return expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    record = commands.add_parser('capture')
    record.add_argument('output', type=Path)
    record.add_argument('--robots', nargs='+', required=True,
                        choices=('robot_1', 'robot_2', 'robot_3', 'robot_4'))
    record.add_argument('--seconds', type=float, required=True)
    check = commands.add_parser('compare')
    check.add_argument('observations', type=Path)
    check.add_argument('expected', type=Path, nargs='?', help='JSON list of expected event fields')
    check.add_argument('--d1-ledger', type=Path, nargs='+', help='Read-only D1 SQLite ledgers')
    args = parser.parse_args()
    if args.command == 'capture':
        if not 0 < args.seconds < float('inf'):
            parser.error('--seconds must be finite and positive')
        capture(args.output, args.robots, args.seconds)
        return 0
    observed = [json.loads(line) for line in args.observations.read_text(encoding='utf-8').splitlines()]
    if (args.expected is None) == (args.d1_ledger is None):
        parser.error('specify a JSON expectation file or --d1-ledger')
    expected = (d1_expectations(args.d1_ledger) if args.d1_ledger
                else json.loads(args.expected.read_text(encoding='utf-8')))
    if not isinstance(expected, list) or not expected or any(
            not isinstance(item, dict) or not item.get('kind') or not item.get('robot')
            for item in expected):
        parser.error('expected must contain records with kind and robot')
    result = compare(observed, expected)
    print(json.dumps(result, indent=2))
    return 0 if result['verdict'] == 'MATCH' else 1


if __name__ == '__main__':
    raise SystemExit(main())
