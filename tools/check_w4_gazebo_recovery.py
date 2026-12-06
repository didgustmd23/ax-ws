#!/usr/bin/env python3
"""Exercise D1 loss/cancel/recovery with real Nav2 and a drive-disabled Gazebo robot."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from ax_interfaces.msg import ActuationState
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/ax_navigation/scripts'))
sys.path.insert(0, str(ROOT / 'tools/tests'))
from navigation_client import NavigationClient
import ros_test_domain


def stop_group(process):
    # Children of a ROS launch may still be exiting after their parent has exited.
    for sig, timeout in ((signal.SIGINT, 6), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
    process.wait(timeout=3)


def verify(output, domain, outage, report, stack):
    domain, lock = ros_test_domain.reserve_domain([domain])
    stack.callback(ros_test_domain.release, lock)
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      ROS_HOME=str(output / 'ros'), GZ_PARTITION=f'ax_w4_d1_{os.getpid()}')
    if ros_test_domain.conflicting_nodes(domain, r'^(?!/ax_test_domain_probe$).*', 2):
        raise RuntimeError('Selected test domain is occupied')
    report['domain'] = domain
    report['partition'] = os.environ['GZ_PARTITION']

    def launch(package, filename, *args):
        log = stack.enter_context((output / (package + '.log')).open('w'))
        command = ['ros2', 'launch', package, filename, *args]
        report['launches'].append(command)
        process = subprocess.Popen(command, start_new_session=True, stdout=log, stderr=log)
        stack.callback(stop_group, process)
        return process

    robot = 'robot_2'
    ros_base = '/ax/' + robot
    role = Path(get_package_share_directory('ax_safety')) / 'config/stop_evidence_ax2.yaml'
    warehouse = ROOT / 'src/ax_localization/maps/ax_warehouse/map.yaml'
    launch('ax_control', 'simulation.launch.py', 'gui:=false', 'robot_ids:=' + robot, 'safety:=true',
           f'safety_stop_evidence_files:={robot}={role}')
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    stack.callback(rclpy.try_shutdown)
    node = rclpy.create_node('w4_gazebo_recovery_check')
    stack.callback(node.destroy_node)
    adapter = NavigationClient(node, robot, output / 'ledger.sqlite')
    stack.callback(adapter.close)
    positions = []

    def odometry(msg):
        pos = msg.pose.pose.position
        positions.append((pos.x, pos.y))

    node.create_subscription(Odometry, ros_base + '/diff_drive_controller/odom', odometry,
                             qos_profile_sensor_data)

    def wait(label, predicate, timeout=40):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(label)
            rclpy.spin_once(node, timeout_sec=.05)
        report['observed'].append(label)
        print(label, flush=True)

    def fresh_stopped():
        adapter._stop_clock()
        if adapter.actuation is None:
            return False
        msg, stamp, received = adapter.actuation
        return (msg.meta.valid and msg.state == ActuationState.STOPPED and not msg.drive_allowed
                and 'SIMULATION_DRIVE_DISABLED' in msg.block_reasons
                and 0 <= node.get_clock().now().nanoseconds - stamp <= adapter.STOP_STATE_MAX_AGE_NS
                and 0 <= adapter._boot() - received <= .3)

    wait('simulated_clock_and_odom', lambda: node.get_clock().now().nanoseconds > 0 and positions, 70)
    sensors = launch('ax_perception', 'sensors.launch.py', 'robot_ids:=' + robot)
    localization = launch('ax_localization', 'localization.launch.py', 'robot_ids:=' + robot,
                          f'map:={warehouse}', 'initial_poses:=robot_2=0,0,0')
    wait('b2_ok_and_both_filtered_scans', lambda: not adapter._input_reason(), 90)
    launch('ax_navigation', 'navigation.launch.py', 'robot_ids:=' + robot)
    for server in ('controller_server', 'planner_server', 'bt_navigator'):
        client = node.create_client(GetState, f'{ros_base}/{server}/get_state')
        wait(server + '_available', client.service_is_ready)
        node.destroy_client(client)
    # Give the already running lifecycle manager's three clients time to discover
    # the servers. ros2cli captures the real STARTUP response for the evidence.
    with (output / 'startup.txt').open('w') as log:
        start = subprocess.Popen(['ros2', 'service', 'call',
                                  ros_base + '/lifecycle_manager_navigation/manage_nodes',
                                  'nav2_msgs/srv/ManageLifecycleNodes', '{command: 0}'],
                                 stdout=log, stderr=log, start_new_session=True)
        try:
            wait('nav_startup_response', lambda: start.poll() is not None, 60)
        finally:
            if start.poll() is None:
                stop_group(start)
    if start.returncode or 'success=True' not in (output / 'startup.txt').read_text():
        raise RuntimeError('Nav2 startup failed')
    wait('real_nav2_and_disabled_gate_ready', lambda: adapter.client.server_is_ready()
         and not adapter._input_reason() and fresh_stopped())
    report['gate_block_reasons'] = list(adapter.actuation[0].block_reasons)
    execution_id = 'w4-gazebo-loss'
    request = dict(execution_id=execution_id, assignment_id='isolated-gazebo-fixture',
                   assignment_generation=1, x=1.4, y=0., yaw=0.)
    row = adapter.submit(**request)
    report['goal_uuid'] = row['goal_uuid']
    def state():
        return adapter.ledger.get(execution_id)['state']
    wait('nav2_accepted', lambda: state() == 'ACTIVE')
    # Nav2, A4 and the simulation clock continue to run while the selected
    # publisher group stops. Each launch has its own process group.
    publisher = sensors if outage == 'b1' else localization
    paused_at = node.get_clock().now().nanoseconds
    os.killpg(publisher.pid, signal.SIGSTOP)
    try:
        wait('d1_hold_recorded', lambda: adapter.ledger.held(robot) is not None, 8)
        report['hold_reason'] = adapter.ledger.held(robot)['reason']
        expected = {'FRONT_STALE', 'REAR_STALE', 'LOCALIZATION_INVALID'} if outage == 'b1' else {'LOCALIZATION_STALE'}
        if report['hold_reason'] not in expected:
            raise RuntimeError('Unexpected hold during injected outage: ' + report['hold_reason'])
        wait('nav2_canceled', lambda: state() == 'CANCELED', 12)
        report['outage_sim_s'] = (node.get_clock().now().nanoseconds - paused_at) / 1e9
    finally:
        os.killpg(publisher.pid, signal.SIGCONT)
    wait('actual_inputs_recovered_and_new_a4_stop', lambda: not adapter._input_reason()
         and fresh_stopped() and adapter.recovery_status(execution_id)['stopped_after_terminal'], 90)
    report['recovery_status'] = adapter.recovery_status(execution_id)
    try:
        adapter.submit(**(request | dict(execution_id='w4-gazebo-unapproved-retry')))
    except ValueError as exc:
        if (not adapter.ledger.held(robot) or 'held' not in str(exc).lower()
                or adapter.ledger.get('w4-gazebo-unapproved-retry') is not None):
            raise
    else:
        raise RuntimeError('Unexpected dispatch after inputs returned')
    report.update(terminal=state(), held_after_inputs_returned=adapter.ledger.held(robot),
                  odom_samples=len(positions),
                  max_odom_displacement_m=max(((x - positions[0][0])**2 + (y - positions[0][1])**2)**.5
                                              for x, y in positions),
                  unapproved_retry_blocked=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--outage', choices=('b1', 'b2'), default='b1')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    report = {'passed': False, 'outage': args.outage, 'observed': [], 'launches': []}
    try:
        with ExitStack() as stack:
            verify(output, args.domain, args.outage, report, stack)
        report['passed'] = True
    finally:
        (output / 'result.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
