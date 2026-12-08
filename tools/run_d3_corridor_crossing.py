#!/usr/bin/env python3
"""Cross a lane from a staged approach in an isolated Gazebo run."""
import argparse
from contextlib import ExitStack
from pathlib import Path
from time import monotonic

from ax_corridor_manager.crossing import CorridorCrossing
from ax_environment.regions import load_regions
from ax_navigation.navigation_client import NavigationClient
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions


def main():
    """Run a single passage against live B3, D3, A4 and Nav2 inputs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', required=True)
    parser.add_argument('--corridor', choices=('corridor_1', 'corridor_2', 'corridor_3'),
                        required=True)
    parser.add_argument('--entrance', choices=('west', 'east'), required=True)
    parser.add_argument('--regions', type=Path, required=True)
    parser.add_argument('--ledger', type=Path, required=True)
    parser.add_argument('--execution-id', required=True)
    parser.add_argument('--assignment-id', required=True)
    parser.add_argument('--assignment-generation', type=int, required=True)
    args = parser.parse_args()
    regions = load_regions(args.regions)
    if regions.get('simulation_only') is not True or regions.get('approved') is not True:
        parser.error('Use the approved Gazebo region file loaded by B3 and D3.')
    if args.assignment_generation <= 0:
        parser.error('An active assignment generation is required.')

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    with ExitStack() as stack:
        stack.callback(rclpy.try_shutdown)
        node = Node('d3_gazebo_crossing',
                    parameter_overrides=[Parameter('use_sim_time', value=True)])
        stack.callback(node.destroy_node)
        navigation = NavigationClient(node, args.robot, args.ledger)
        stack.callback(navigation.close)
        deadline = monotonic() + 30.0
        while rclpy.ok():
            try:
                navigation._check_ready()
                break
            except RuntimeError as error:
                if monotonic() >= deadline:
                    node.get_logger().error(str(error))
                    return 1
                rclpy.spin_once(node, timeout_sec=0.1)
        crossing = CorridorCrossing(
            node, navigation, regions, args.corridor, args.entrance,
            execution_id=args.execution_id, assignment_id=args.assignment_id,
            assignment_generation=args.assignment_generation,
        )
        stack.callback(crossing.close)
        phase = ''
        while rclpy.ok() and crossing.phase not in ('released', 'failed'):
            try:
                rclpy.spin_once(node, timeout_sec=0.05)
                if phase != crossing.advance():
                    phase = crossing.phase
                    node.get_logger().info(f'{args.corridor}: {phase} {crossing.grant_id}')
            except KeyboardInterrupt:
                crossing.abort('crossing interrupted')
        if crossing.phase != 'released':
            node.get_logger().error(f'{args.corridor}: {crossing.failure}')
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
