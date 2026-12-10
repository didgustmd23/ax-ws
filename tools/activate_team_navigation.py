"""Activate each Gazebo Nav2 lifecycle manager once its services are ready."""

import argparse
import json
from pathlib import Path
from time import monotonic

from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def response(node, client, request, timeout):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        client.remove_pending_request(future)
        return None
    return future.result()


def activate(node, robots, report, timeout):
    deadline = monotonic() + timeout
    active = []
    failed = None
    try:
        for robot in robots:
            base = f'/ax/{robot}'
            manager = f'{base}/lifecycle_manager_navigation'
            status = node.create_client(Trigger, f'{manager}/is_active')
            manage = node.create_client(ManageLifecycleNodes, f'{manager}/manage_nodes')
            state = [node.create_client(GetState, f'{base}/{name}/get_state')
                     for name in ('controller_server', 'planner_server', 'bt_navigator')]
            for client in (status, manage, *state):
                if not client.wait_for_service(timeout_sec=max(0., deadline - monotonic())):
                    raise RuntimeError(f'{robot} Nav2 lifecycle discovery timed out')
            for client in state:
                while monotonic() < deadline and response(node, client, GetState.Request(), 2.) is None:
                    pass
                if monotonic() >= deadline:
                    raise RuntimeError(f'{robot} Nav2 lifecycle nodes did not answer')
            current = None
            while current is None and monotonic() < deadline:
                current = response(node, status, Trigger.Request(), 2.)
            if current is None:
                raise RuntimeError(f'{robot} Nav2 lifecycle manager did not answer')
            if not current.success:
                result = response(node, manage,
                                  ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP),
                                  max(0., deadline - monotonic()))
                if result is None or not result.success:
                    raise RuntimeError(f'{robot} Nav2 startup did not complete')
            active.append(robot)
            node.get_logger().info(f'{robot} Nav2 lifecycle active')
    except RuntimeError as error:
        failed = str(error)
        raise
    finally:
        pending = report.with_suffix('.tmp')
        pending.write_text(json.dumps({'active': active, 'failure': failed}), encoding='utf-8')
        pending.replace(report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('robots', nargs='+', choices=('robot_1', 'robot_2', 'robot_3', 'robot_4'))
    parser.add_argument('--timeout', type=float, default=100.)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node('ax_team_nav2_startup', start_parameter_services=False)
    try:
        activate(node, args.robots, args.report, args.timeout)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
