#!/usr/bin/env python3
"""Exercise D1 loss/cancel/recovery with real Nav2 and a drive-disabled Gazebo robot."""
import argparse
from collections import Counter
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import rclpy
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from ax_interfaces.msg import (
    ActuationState, InventorySnapshot, RegisteredLocation, RobotStopPose, SafetyState,
)
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/ax_navigation/scripts'))
sys.path.insert(0, str(ROOT / 'tools/tests'))
from navigation_client import NavigationClient
import ros_test_domain
from waiting_location import waiting_goal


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


def verify(output, domain, outage, report, stack, *, four_robots=False, all_nav2=False,
           navigation_only=False, measure_idle_d2=False, waiting_fixture=None, dds_profile=None,
           benchmark_only=False, measure_stages=False, benchmark_seconds=60, waiting_map=None,
           lazy_arm_rgbd=False, waiting_plan_only=False, waiting_robot='robot_2'):
    launch_files = {
        'ax_control': 'simulation.launch.py',
        'ax_perception': 'sensors.launch.py',
        'ax_localization': 'localization.launch.py',
        'ax_navigation': 'navigation.launch.py',
    }
    if measure_idle_d2:
        launch_files['ax_fleet_manager'] = 'd2_live_dev.launch.py'
    for package, filename in launch_files.items():
        path = Path(get_package_share_directory(package)) / 'launch' / filename
        if not path.is_file():
            raise FileNotFoundError(f'Build {package} and source its overlay; launch file missing: {path}')

    domain, lock = ros_test_domain.reserve_domain([domain])
    stack.callback(ros_test_domain.release, lock)
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      ROS_HOME=str(output / 'ros'), GZ_PARTITION=f'ax_w4_d1_{os.getpid()}')
    if dds_profile is not None:
        os.environ.update(RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                          ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT',
                          FASTRTPS_DEFAULT_PROFILES_FILE=str(dds_profile.resolve(strict=True)))
        report['dds_profile'] = str(dds_profile)
    if ros_test_domain.conflicting_nodes(domain, r'^(?!/ax_test_domain_probe$).*', 2):
        raise RuntimeError('Selected test domain is occupied')
    report['domain'] = domain
    report['partition'] = os.environ['GZ_PARTITION']
    if os.environ.get('ROS_DISCOVERY_SERVER'):
        report['discovery_server'] = os.environ['ROS_DISCOVERY_SERVER']
    if navigation_only:
        os.environ['AX_SIM_LAZY_CAMERAS'] = 'true'
    report['navigation_only'] = navigation_only
    profile = {}
    profile_mode = os.environ.get('AX_SIM_LOW_LOAD_PROFILE', 'false').lower()
    profile_files = {'true': 'low_load_profile.yaml', 'standby': 'rtf1_standby_profile.yaml'}
    if profile_mode in profile_files:
        profile_path = Path(get_package_share_directory('ax_description')) / 'config' / profile_files[profile_mode]
        profile = yaml.safe_load(profile_path.read_text(encoding='utf-8'))
        report['low_load_profile'] = profile
        report['requested_physics_step_ms'] = profile['physics_step_ms']
    elif os.environ.get('AX_SIM_PHYSICS_STEP_MS'):
        report['requested_physics_step_ms'] = int(os.environ['AX_SIM_PHYSICS_STEP_MS'])
    report['sensor_configuration'] = {
        'camera_width': int(profile.get('camera_width', os.environ.get('AX_SIM_CAMERA_WIDTH', '640'))),
        'camera_rate_hz': float(profile.get('camera_rate_hz', os.environ.get('AX_SIM_CAMERA_RATE_HZ', '15'))),
        'lidar_rate_hz': float(profile.get('lidar_rate_hz', os.environ.get('AX_SIM_LIDAR_RATE_HZ', '10'))),
        'lazy_camera_bridges': bool(profile) or os.environ.get('AX_SIM_LAZY_CAMERAS', 'false').lower() == 'true',
        'lazy_arm_rgbd': lazy_arm_rgbd and not navigation_only,
    }
    if os.environ.get('AX_SIM_CLOCK_MAX_HZ'):
        report['clock_max_publish_hz'] = float(os.environ['AX_SIM_CLOCK_MAX_HZ'])
    if os.environ.get('AX_SIM_SERIAL_POSTUPDATES', 'false').lower() == 'true':
        report['gazebo_parallel_postupdates'] = False

    def launch(package, filename, *args, label=None):
        log = stack.enter_context((output / ((label or package) + '.log')).open('w'))
        command = ['ros2', 'launch', package, filename, *args]
        report['launches'].append(command)
        process = subprocess.Popen(command, start_new_session=True, stdout=log, stderr=log)
        stack.callback(stop_group, process)
        return process

    robot = waiting_robot
    robot_ids = 'robot_1,robot_2,robot_3,robot_4' if four_robots else robot
    odom_robots = set(robot_ids.split(','))
    ros_base = '/ax/' + robot
    stop_evidence = 'stop_evidence_ax1.yaml' if robot == 'robot_1' else 'stop_evidence_ax2.yaml'
    role = Path(get_package_share_directory('ax_safety')) / 'config' / stop_evidence
    warehouse = ROOT / 'src/ax_localization/maps/ax_warehouse/map.yaml'
    if waiting_map is not None:
        baseline = yaml.safe_load(warehouse.read_text(encoding='utf-8'))
        candidate = yaml.safe_load(waiting_map.read_text(encoding='utf-8'))
        if any(candidate.get(key) != baseline.get(key) for key in ('origin', 'resolution', 'mode')):
            raise ValueError('Waiting map must keep the adopted map origin, resolution and mode')
        warehouse = waiting_map
        report['waiting_map_development_override'] = str(waiting_map)
    launch('ax_control', 'simulation.launch.py', 'gui:=false', 'robot_ids:=' + robot_ids, 'safety:=true',
           f'safety_stop_evidence_files:={robot}={role}')
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    stack.callback(rclpy.try_shutdown)
    node = rclpy.create_node('w4_gazebo_recovery_check')
    stack.callback(node.destroy_node)
    adapter = NavigationClient(node, robot, output / 'ledger.sqlite')
    report['scan_receive_timeout_s'] = adapter.watchdog.scan_receive_timeout_s
    stack.callback(adapter.close)
    positions = []
    odom_seen = set()
    nav2_events = {}
    lock_observation = None
    drive_permission_seen = False

    def observe_gate(message):
        nonlocal lock_observation, drive_permission_seen
        if (message.robot_id == robot and message.meta.source_id == 'a4_safety_gate'
                and message.meta.schema_version == 2):
            lock_observation = (message, time.monotonic())
            drive_permission_seen |= message.drive_allowed

    def nav2_status(message):
        for item in message.status_list:
            key = bytes(item.goal_info.goal_id.uuid).hex()
            history = nav2_events.setdefault(key, [])
            if not history or history[-1] != item.status:
                history.append(item.status)

    def odometry(msg):
        pos = msg.pose.pose.position
        positions.append((pos.x, pos.y))
        odom_seen.add(robot)

    node.create_subscription(Odometry, ros_base + '/diff_drive_controller/odom', odometry,
                             qos_profile_sensor_data)
    peer_odometry = [
        node.create_subscription(Odometry, f'/ax/{peer}/diff_drive_controller/odom',
                                 lambda _, peer=peer: odom_seen.add(peer), qos_profile_sensor_data)
        for peer in sorted(odom_robots - {robot})
    ]
    node.create_subscription(GoalStatusArray, ros_base + '/navigate_to_pose/_action/status',
                             nav2_status, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(ActuationState, ros_base + '/safety/actuation_state', observe_gate,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def wait(label, predicate, timeout=40, *, record_timeout=True):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                if not record_timeout:
                    raise TimeoutError(label)
                report['timeout'] = label
                report['input_reason_at_timeout'] = adapter._input_reason()
                report['nav2_ready_at_timeout'] = adapter.client.server_is_ready()
                if adapter.actuation is not None:
                    message, stamp, received = adapter.actuation
                    report['actuation_at_timeout'] = dict(
                        valid=message.meta.valid, state=message.state, drive_allowed=message.drive_allowed,
                        block_reasons=list(message.block_reasons),
                        ros_age_s=(node.get_clock().now().nanoseconds - stamp) / 1e9,
                        wall_age_s=adapter._boot() - received)
                raise TimeoutError(label)
            rclpy.spin_once(node, timeout_sec=.05)
        report['observed'].append(label)
        print(label, flush=True)

    def measure_stage(name):
        if not measure_stages:
            return
        end = time.monotonic() + 8
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        start = time.monotonic()
        sim_start = node.get_clock().now().nanoseconds
        while time.monotonic() - start < 30:
            rclpy.spin_once(node, timeout_sec=.05)
        elapsed = time.monotonic() - start
        rtf = (node.get_clock().now().nanoseconds - sim_start) / 1e9 / elapsed
        report.setdefault('stages', {})[name] = {'wall_s': elapsed, 'rtf': rtf}
        print(f'{name}: RTF {rtf:.3f}', flush=True)

    def fresh_stopped():
        adapter._stop_clock()
        if adapter.actuation is None:
            return False
        msg, stamp, received = adapter.actuation
        return (msg.meta.valid and msg.state == ActuationState.STOPPED and not msg.drive_allowed
                and 'SIMULATION_DRIVE_DISABLED' in msg.block_reasons
                and 0 <= node.get_clock().now().nanoseconds - stamp <= adapter.STOP_STATE_MAX_AGE_NS
                and 0 <= adapter._boot() - received <= .3)

    def fresh_locked():
        if lock_observation is None or drive_permission_seen:
            return False
        msg, received = lock_observation
        return (not msg.drive_allowed and 'SIMULATION_DRIVE_DISABLED' in msg.block_reasons
                and 0 <= time.monotonic() - received <= .3)

    wait('simulated_clock_and_odom',
         lambda: node.get_clock().now().nanoseconds > 0 and odom_seen == odom_robots,
         135 if four_robots else 70)
    for subscription in peer_odometry:
        node.destroy_subscription(subscription)
    measure_stage('gazebo_a4_b4')
    sensor_args = ['robot_ids:=' + robot_ids]
    if navigation_only:
        sensor_args.append('process_cameras:=false')
    elif profile_mode == 'standby':
        sensor_args.append('lazy_rgb:=true')
    if lazy_arm_rgbd and not navigation_only:
        sensor_args.append('lazy_arm_rgbd:=true')
    sensors = launch('ax_perception', 'sensors.launch.py', *sensor_args)
    if measure_stages:
        wait('b1_filtered_scans_ready',
             lambda: all(key in adapter.watchdog.samples for key in ('front', 'rear')), 60)
    measure_stage('with_b1')
    navigation_ids = robot_ids if all_nav2 else robot
    # Planned world spawn positions expressed in the warehouse map frame.
    spawn_poses = {'robot_1': '-3.2,-2.4,0', 'robot_2': '0,0,0',
                   'robot_3': '-10.2,-2.4,0', 'robot_4': '-6.2,-2.4,0'}
    poses = ';'.join(f'{name}={spawn_poses[name]}' for name in navigation_ids.split(','))
    map_odom_received = set()
    def observe_localization_tf(message):
        for transform in message.transforms:
            if transform.header.frame_id == 'map':
                map_odom_received.add(transform.child_frame_id)

    map_odom_sub = node.create_subscription(TFMessage, '/tf', observe_localization_tf, 100)
    required_odom_frames = {f'{name}/odom' for name in navigation_ids.split(',')}
    report['b2_startup_attempts'] = []
    attempts = 2 if all_nav2 else 1
    for attempt in range(attempts):
        suffix = '' if attempt == 0 else f'_retry_{attempt}'
        localization_report = output / f'b2_startup{suffix}.json'
        map_odom_received.clear()
        localization = launch('ax_localization', 'localization.launch.py', 'robot_ids:=' + navigation_ids,
                              f'map:={warehouse}', f'initial_poses:={poses}',
                              f'startup_report:={localization_report}', label=f'ax_localization{suffix}')
        state = {}

        def localization_ready_or_failed():
            if localization_report.is_file():
                state.update(json.loads(localization_report.read_text()))
            return (state.get('status') == 'failed' or localization.poll() is not None
                    or (state.get('status') == 'active' and required_odom_frames <= map_odom_received))

        timed_out = False
        try:
            wait(f'b2_lifecycle_attempt_{attempt + 1}', localization_ready_or_failed, 90,
                 record_timeout=False)
        except TimeoutError:
            timed_out = True
        ready = (localization.poll() is None and state.get('status') == 'active'
                 and required_odom_frames <= map_odom_received)
        report['b2_startup_attempts'].append({
            'report': localization_report.name, 'status': state.get('status'),
            'timed_out': timed_out,
            'failure': state.get('failure'), 'exit_code': localization.poll(),
            'missing_map_odom_frames': sorted(required_odom_frames - map_odom_received),
        })
        if ready:
            report['observed'].append('b2_lifecycle_and_map_odom_ready')
            break
        stop_group(localization)
    else:
        raise RuntimeError('B2 startup did not reach all required map→odom transforms')
    node.destroy_subscription(map_odom_sub)
    wait('b2_ok_and_both_filtered_scans', lambda: not adapter._input_reason(), 90)
    measure_stage('with_b2')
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
    report['nav2_started'] = [robot]
    if all_nav2:
        for peer in (name for name in navigation_ids.split(',') if name != robot):
            launch('ax_navigation', 'navigation.launch.py', 'robot_ids:=' + peer,
                   label='ax_navigation_' + peer)
            manager_prefix = f'/ax/{peer}/lifecycle_manager_navigation'
            manager = node.create_client(
                ManageLifecycleNodes, manager_prefix + '/manage_nodes')
            wait(f'{peer}_nav2_manager_available', manager.service_is_ready, 60)
            # Discovery exposes the service before Nav2 finishes wiring its internal clients.
            # Probe the callback group without issuing a lifecycle command until it responds.
            status = node.create_client(Trigger, manager_prefix + '/is_active')
            deadline = time.monotonic() + 45
            ready = False
            while not ready and time.monotonic() < deadline:
                if not status.service_is_ready():
                    rclpy.spin_once(node, timeout_sec=.05)
                    continue
                ping = status.call_async(Trigger.Request())
                ping_deadline = min(deadline, time.monotonic() + 2)
                while not ping.done() and time.monotonic() < ping_deadline:
                    rclpy.spin_once(node, timeout_sec=.05)
                ready = ping.done()
                if not ready:
                    status.remove_pending_request(ping)
            node.destroy_client(status)
            if not ready:
                report['timeout'] = f'{peer}_nav2_manager_callbacks'
                raise TimeoutError(report['timeout'])
            startup = manager.call_async(ManageLifecycleNodes.Request(command=0))
            wait(f'{peer}_nav2_startup_response', startup.done, 90)
            if not startup.result().success:
                raise RuntimeError(f'{peer} Nav2 startup failed')
            report['nav2_started'].append(peer)
            node.destroy_client(manager)
    if measure_idle_d2:
        measure_stage('with_four_nav2')
        measure_sensors_with_idle_d2(node, launch, output, robot_ids, report, wait,
                                     duration=benchmark_seconds if benchmark_only else 20)
        if benchmark_only:
            return
    observe_drive_lock = four_robots or waiting_plan_only
    lock_ready = fresh_locked if observe_drive_lock else fresh_stopped
    wait('real_nav2_and_disabled_gate_ready', lambda: adapter.client.server_is_ready()
         and not adapter._input_reason() and lock_ready())
    gate = lock_observation[0] if observe_drive_lock else adapter.actuation[0]
    report['gate_block_reasons'] = list(gate.block_reasons)
    report['a4_stopped_before_goal'] = fresh_stopped()
    execution_id = 'w4-gazebo-loss'
    request = dict(execution_id=execution_id, assignment_id='isolated-gazebo-fixture',
                   assignment_generation=1)
    if waiting_fixture is not None:
        location, regions, args = fixture_wait(waiting_fixture, robot, report)
        if not regions['approved']:
            try:
                if waiting_plan_only:
                    waiting_goal(location, regions=regions, **args)
                else:
                    adapter.submit_waiting(location, regions=regions, **args, **request)
            except ValueError as error:
                if 'Approved B3' not in str(error) or adapter.get_execution(execution_id) is not None:
                    raise
                check = 'unapproved_wait_rejected' if waiting_plan_only else 'unapproved_dispatch_rejected'
                report['waiting_fixture'][check] = True
            else:
                raise RuntimeError('An unapproved wait was dispatched')
        test_regions = regions | {'approved': True}
        x, y, yaw = waiting_goal(location, regions=test_regions, **args)
        check_wait_plan(node, ros_base, x, y, wait, report, location.stop_poses[0].position_tolerance_m)
        if waiting_plan_only:
            wait('a4_drive_locked_after_plan', fresh_locked)
            report['drive_allowed_seen'] = drive_permission_seen
            return
        row = dispatch_wait_through_d2(node, wait, adapter, location, regions, args, request)
        report['waiting_fixture']['d2_inventory_dispatch'] = True
    else:
        x, y, yaw = (1.4, 0., 0.)
        row = adapter.submit(x=x, y=y, yaw=yaw, **request)
    request.update(x=x, y=y, yaw=yaw)
    report['goal_uuid'] = row['goal_uuid']
    def state():
        return adapter.ledger.get(execution_id)['state']
    wait('nav2_accepted', lambda: state() == 'ACTIVE')
    if four_robots:
        running_at = time.monotonic()
        running_sim = node.get_clock().now().nanoseconds
        while time.monotonic() - running_at < 8:
            rclpy.spin_once(node, timeout_sec=.05)
            reason = adapter._input_reason()
            if reason or state() != 'ACTIVE':
                raise RuntimeError(f'Healthy active window ended: {state()} {reason}')
            if not fresh_locked():
                raise RuntimeError('A4 drive lock could not be verified during isolated Nav2 test')
        report['healthy_active_wall_s'] = time.monotonic() - running_at
        report['healthy_active_rtf'] = (
            (node.get_clock().now().nanoseconds - running_sim) / 1e9
            / report['healthy_active_wall_s'])
    # Nav2, A4 and the simulation clock continue to run while the selected
    # publisher group stops. Each launch has its own process group.
    publisher = sensors if outage == 'b1' else localization
    paused_at = node.get_clock().now().nanoseconds
    paused_wall = time.monotonic()
    os.killpg(publisher.pid, signal.SIGSTOP)
    try:
        wait('d1_hold_recorded', lambda: adapter.ledger.held(robot) is not None, 8)
        report['hold_reason'] = adapter.ledger.held(robot)['reason']
        report['outage_to_hold_wall_s'] = time.monotonic() - paused_wall
        expected = {'FRONT_STALE', 'REAR_STALE', 'LOCALIZATION_INVALID'} if outage == 'b1' else {'LOCALIZATION_STALE'}
        if report['hold_reason'] not in expected:
            raise RuntimeError('Unexpected hold during injected outage: ' + report['hold_reason'])
        wait('nav2_canceled', lambda: state() == 'CANCELED', 12)
        wait('independent_nav2_status_canceled', lambda: GoalStatus.STATUS_CANCELED
             in nav2_events.get(row['goal_uuid'], ()), 12)
        report['independent_nav2_status'] = nav2_events[row['goal_uuid']]
        report['outage_sim_s'] = (node.get_clock().now().nanoseconds - paused_at) / 1e9
    finally:
        os.killpg(publisher.pid, signal.SIGCONT)
    if four_robots:
        wait('actual_inputs_recovered_with_drive_locked', lambda: not adapter._input_reason()
             and fresh_locked(), 90)
        stop_deadline = time.monotonic() + 8
        while not adapter.recovery_status(execution_id)['stopped_after_terminal']:
            if time.monotonic() >= stop_deadline:
                break
            rclpy.spin_once(node, timeout_sec=.05)
    else:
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


def fixture_wait(location_id, robot, report):
    regions = json.loads((ROOT / 'src/ax_environment/config/ax_warehouse_regions.json')
                         .read_text(encoding='utf-8'))
    map_info = yaml.safe_load((ROOT / 'src/ax_localization/maps/ax_warehouse/map_info.yaml')
                              .read_text(encoding='utf-8'))
    mobility = yaml.safe_load((ROOT / 'src/ax_description/config/a1_validation.yaml')
                              .read_text(encoding='utf-8'))['mobility']
    x, y = {'wait_src': (-1.05, 1.5), 'wait_dst': (14.3, 3.5)}[location_id]
    role = 'MANIPULATOR' if robot == 'robot_1' else 'TRANSPORTER'
    if location_id == 'wait_dst' and role == 'MANIPULATOR':
        x -= .025  # AX1's wider footprint needs the documented offset at the destination.
    stop = RobotStopPose(robot_role=role, position_tolerance_m=.1, yaw_tolerance_rad=.1)
    stop.pose.header.frame_id = 'map'
    stop.pose.pose.position.x, stop.pose.pose.position.y = x, y
    stop.pose.pose.orientation.w = 1.
    revision = map_info['map_revision']
    location = RegisteredLocation(location_id=location_id, location_revision=1,
                                  map_revision=revision, purpose='WAIT',
                                  state=RegisteredLocation.AVAILABLE, stop_poses=[stop])
    args = dict(map_revision=revision, location_revision=1, role=role, footprint=mobility[robot]['footprint_xy_m'])
    report['waiting_fixture'] = dict(location_id=location_id, robot_id=robot, robot_role=role,
                                     map_revision=revision, pose=(x, y, 0.),
                                     b3_approved=regions['approved'], drive_locked=True)
    return location, regions, args


def dispatch_wait_through_d2(node, wait, adapter, location, regions, args, request):
    from ax_fleet_manager.dev_fixtures import catalog_dict
    from ax_fleet_manager.inventory import parse_catalog
    from ax_fleet_manager.live_adapters import D1NavigationPort, WaitingInput
    from ax_fleet_manager.ports import PortError

    clock = node.get_clock().now
    manipulator = args['role'] == 'MANIPULATOR'
    mobility_model = 'robot_1' if manipulator else 'robot_2'
    mobility = {mobility_model: {'footprint_xy_m': args['footprint']}}
    raw_catalog = catalog_dict({location.location_id: 'WAIT'},
                               map_revision=location.map_revision,
                               revision=location.location_revision)
    catalog = parse_catalog(raw_catalog)
    side = 'src' if location.location_id == 'wait_src' else 'dst'
    role = 'manipulator' if manipulator else 'transporter'
    intent = SimpleNamespace(robot_id=adapter.robot, step_key=f'{side}_nav_{role}',
                             args=dict(location_id=location.location_id,
                                       map_revision=location.map_revision,
                                       location_revision=location.location_revision),
                             execution=request)
    test_regions = regions | {'approved': True}
    waiting = WaitingInput(clock, regions, mobility)
    port = D1NavigationPort({adapter.robot: adapter}, catalog, enabled=True, waiting_input=waiting)
    topic = '/ax/dev/d2/inventory'
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(InventorySnapshot, topic, qos)
    subscription = node.create_subscription(InventorySnapshot, topic, waiting.observe, qos)
    try:
        msg = InventorySnapshot(map_revision=location.map_revision, locations=[location])
        msg.meta.source_id = 'd2_dev_intake'
        msg.meta.source_session_id = 'isolated-wait-fixture'
        msg.meta.schema_version = 1
        msg.meta.revision = 1
        msg.meta.valid = True
        msg.meta.header.stamp = clock().to_msg()
        publisher.publish(msg)
        wait('d2_wait_inventory_received', lambda: waiting.snapshot is not None, 3)
        if not regions['approved']:
            try:
                port.dispatch(intent)
            except PortError as error:
                if (str(error) != 'D1_SUBMIT_REJECTED:ValueError'
                        or adapter.get_execution(request['execution_id']) is not None):
                    raise
            else:
                raise RuntimeError('D2 dispatched a wait using unapproved B3 geometry')
        # The generated approval is local to the test and drive remains locked.
        waiting.regions = test_regions
        uuid = port.dispatch(intent)
        row = adapter.get_execution(request['execution_id'])
        if row is None or row['goal_uuid'] != uuid:
            raise RuntimeError('D2 response disagrees with the D1 execution ledger')
        return row
    finally:
        node.destroy_subscription(subscription)
        node.destroy_publisher(publisher)


def check_wait_plan(node, ros_base, x, y, wait, report, position_tolerance):
    """Ask the active planner for a path without instructing the robot to move."""
    wait_for_static_costmap(node, ros_base, wait)
    client = ActionClient(node, ComputePathToPose, ros_base + '/compute_path_to_pose')
    try:
        wait('wait_planner_ready', client.server_is_ready)
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position.x, goal.goal.pose.position.y = x, y
        goal.goal.pose.orientation.w = 1.
        attempts = report['waiting_fixture']['planner_attempts'] = []
        for planner in ('GridBased', 'GridDijkstra'):
            goal.planner_id = planner
            goal.goal.header.stamp = node.get_clock().now().to_msg()
            request = client.send_goal_async(goal)
            wait('wait_plan_accepted', request.done)
            handle = request.result()
            if not handle.accepted:
                attempts.append(dict(planner=planner, accepted=False))
                continue
            future = handle.get_result_async()
            wait('wait_plan_result', future.done)
            result = future.result()
            attempts.append(dict(planner=planner, accepted=True, status=result.status))
            path = result.result.path.poses
            if result.status == GoalStatus.STATUS_SUCCEEDED and path:
                break
        else:
            raise RuntimeError(f'Nav2 returned no usable waiting path: {attempts}')
        report['waiting_fixture']['planner_id'] = planner
        report['waiting_fixture']['plan_status'] = result.status
        report['waiting_fixture']['path_pose_count'] = len(path)
        end = [path[-1].pose.position.x, path[-1].pose.position.y]
        report['waiting_fixture']['path_end_xy'] = end
        if math.dist(end, (x, y)) > position_tolerance:
            raise RuntimeError('Nav2 waiting path ends outside the registered position tolerance')
        samples = []
        for entry in path:
            position, orientation = entry.pose.position, entry.pose.orientation
            yaw = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                             1 - 2 * (orientation.y ** 2 + orientation.z ** 2))
            samples.append([position.x, position.y, yaw])
        report['waiting_fixture']['path_xy_yaw'] = samples
    finally:
        client.destroy()


def wait_for_static_costmap(node, ros_base, wait):
    """Nav2 can activate before its global costmap has loaded the static map."""
    received = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def geometry(message, key):
        info = message.info
        position = info.origin.position
        received[key] = (message.header.frame_id, info.width, info.height,
                         info.resolution, position.x, position.y)

    def same_geometry():
        source, current = received.get('map'), received.get('costmap')
        return (source is not None and current is not None and source[:3] == current[:3]
                and all(math.isclose(a, b, rel_tol=0, abs_tol=1e-6)
                        for a, b in zip(source[3:], current[3:])))

    source = node.create_subscription(OccupancyGrid, '/map', lambda msg: geometry(msg, 'map'), qos)
    costmap = node.create_subscription(OccupancyGrid, ros_base + '/global_costmap/costmap',
                                       lambda msg: geometry(msg, 'costmap'), qos)
    try:
        wait('Nav2 global costmap loaded its static map', same_geometry, 20)
    finally:
        node.destroy_subscription(costmap)
        node.destroy_subscription(source)


def measure_sensors_with_idle_d2(node, launch, output, robot_ids, report, wait, *, duration):
    store = output / 'd2.sqlite'
    d1 = output / 'd2_navigation'
    d1.mkdir()
    share = Path(get_package_share_directory('ax_fleet_manager'))
    fixture = json.loads((share / 'config/dev_live.json').read_text(encoding='utf-8'))
    fixture.update(fixture_id='idle_load_only', note='Idle load measurement without task dispatch',
                   tasks=[], assignments={})
    fixture_path = output / 'd2_idle_fixture.json'
    fixture_path.write_text(json.dumps(fixture), encoding='utf-8')
    process = launch('ax_fleet_manager', 'd2_live_dev.launch.py', f'store_path:={store}',
                     f'd1_store_dir:={d1}', f'live_file:={fixture_path}', 'robot_ids:=' + robot_ids)
    scans = {}
    scan_stamp_ages = {}
    scan_stamp_anomalies = {}
    last_scan_stamp = {}
    safety = {}
    safety_inputs = {}
    safety_receipts = {}
    camera_health = {}
    scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    safety_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def observe_scan(message, key):
        scans[key].append(time.monotonic())
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds - stamp) / 1e9
        scan_stamp_ages[key].append(age)
        if stamp <= last_scan_stamp.get(key, 0):
            scan_stamp_anomalies[key] += 1
        last_scan_stamp[key] = stamp

    def observe_safety(message, robot):
        safety[robot][message.reason_code] += 1
        safety_receipts[robot].append(time.monotonic())
        for name in ('front_sensor_valid', 'rear_sensor_valid', 'localization_valid'):
            safety_inputs[robot][name] += not getattr(message, name)

    def observe_sensor_health(message):
        for status in message.status:
            if status.name.endswith(('/synchronized', '/depth_valid')):
                camera_health.setdefault(status.name, Counter())[
                    'ok' if status.level == DiagnosticStatus.OK else 'invalid'] += 1

    for robot in robot_ids.split(','):
        for direction in ('front', 'rear'):
            key = robot + '/' + direction
            scans[key] = []
            scan_stamp_ages[key] = []
            scan_stamp_anomalies[key] = 0
            node.create_subscription(LaserScan, f'/ax/{robot}/sensors/{direction}_lidar/scan_filtered',
                                     lambda msg, key=key: observe_scan(msg, key), scan_qos)
        safety[robot] = Counter()
        safety_inputs[robot] = Counter()
        safety_receipts[robot] = []
        node.create_subscription(SafetyState, f'/ax/{robot}/safety/state',
                                 lambda msg, robot=robot: observe_safety(msg, robot),
                                 safety_qos)
        node.create_subscription(DiagnosticArray, f'/ax/{robot}/sensors/health',
                                 observe_sensor_health, 1)
    wait('idle_d2_and_b4_ready', lambda: store.is_file() and len(list(d1.glob('*.sqlite'))) == 4
         and all(safety.values()) and all(scans.values()) and process.poll() is None, 50)
    for stream in (*scans.values(), *scan_stamp_ages.values(), *safety.values(),
                   *safety_inputs.values(), *safety_receipts.values()):
        stream.clear()
    scan_stamp_anomalies = dict.fromkeys(scans, 0)
    camera_health.clear()
    start = time.monotonic()
    clock = node.get_clock().now().nanoseconds
    window_start, window_clock = start, clock
    rtf_windows = []
    now = start
    while now - start < duration:
        rclpy.spin_once(node, timeout_sec=.05)
        now = time.monotonic()
        if now - window_start >= 5:
            sim_now = node.get_clock().now().nanoseconds
            rtf_windows.append((sim_now - window_clock) / 1e9 / (now - window_start))
            window_start, window_clock = now, sim_now
    end = time.monotonic()
    def gaps(streams):
        return {key: max(b - a for a, b in zip([start] + values, values + [end]))
                for key, values in streams.items()}

    report['idle_d2_load'] = {
        'wall_s': end - start,
        'rtf': (node.get_clock().now().nanoseconds - clock) / 1e9 / (end - start),
        'rtf_5s_windows': rtf_windows,
        'scan_max_gap_s': gaps(scans),
        'scan_samples': {key: len(values) for key, values in scans.items()},
        'observer_scan_max_stamp_age_s': {key: max(values, default=None)
                                          for key, values in scan_stamp_ages.items()},
        'observer_scan_nonadvancing_stamps': scan_stamp_anomalies,
        'b4_reasons': safety,
        'b4_invalid_counts': safety_inputs,
        'b4_max_gap_s': gaps(safety_receipts),
        'rgbd_health': camera_health,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--outage', choices=('b1', 'b2'), default='b1')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--four-robots', action='store_true',
                        help='Run four Gazebo/B1 robots and exercise Nav2 on robot_2')
    parser.add_argument('--all-nav2', action='store_true',
                        help='Start B2 and Nav2 for all four robots, then exercise robot_2')
    parser.add_argument('--navigation-only', action='store_true',
                        help='Disable B1 camera processing and use lazy camera bridges')
    parser.add_argument('--lazy-arm-rgbd', action='store_true',
                        help='Connect arm RGB-D inputs when B1 has a consumer')
    parser.add_argument('--measure-idle-d2', action='store_true',
                        help='Measure scans and B4 for 20 seconds with four robots and idle D2')
    parser.add_argument('--benchmark-only', action='store_true',
                        help='Measure 60 seconds without issuing a navigation goal')
    parser.add_argument('--benchmark-seconds', type=int,
                        help='Set the wall-clock measurement duration in benchmark-only mode')
    parser.add_argument('--measure-stages', action='store_true',
                        help='Measure each added workload before the idle D2 benchmark')
    parser.add_argument('--waiting-fixture', choices=('wait_src', 'wait_dst'),
                        help='Exercise a rev-matched development wait pose with drive locked')
    parser.add_argument('--waiting-plan-only', action='store_true',
                        help='Check the unapproved wait guard and compute a Nav2 path without dispatching a drive goal')
    parser.add_argument('--waiting-robot', choices=('robot_1', 'robot_2'), default='robot_2',
                        help='Use the AX1 manipulator or AX2 transporter wait pose')
    parser.add_argument('--waiting-map', type=Path,
                        help='Use a development map with the same geometry in a drive-locked waiting test')
    parser.add_argument('--dds-profile', type=Path,
                        help='Use the AX loopback DDS XML profile without RMW discovery overrides')
    args = parser.parse_args()
    if args.measure_idle_d2 and not args.all_nav2:
        parser.error('--measure-idle-d2 requires --all-nav2')
    if args.benchmark_only and (not args.measure_idle_d2 or args.waiting_fixture):
        parser.error('--benchmark-only requires --measure-idle-d2 and no waiting fixture')
    if args.measure_stages and not args.benchmark_only:
        parser.error('--measure-stages requires --benchmark-only')
    if args.benchmark_seconds is not None and (not args.benchmark_only or args.benchmark_seconds < 5):
        parser.error('--benchmark-seconds requires --benchmark-only and at least five seconds')
    if (args.waiting_map is not None or args.waiting_plan_only) and args.waiting_fixture is None:
        parser.error('--waiting-map and --waiting-plan-only require --waiting-fixture')
    if args.waiting_robot != 'robot_2' and not args.waiting_plan_only:
        parser.error('--waiting-robot robot_1 requires --waiting-plan-only')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    report = {'passed': False, 'benchmark_only': args.benchmark_only,
              'outage': args.outage, 'observed': [], 'launches': [],
              'waiting_plan_only': args.waiting_plan_only}
    try:
        with ExitStack() as stack:
            verify(output, args.domain, args.outage, report, stack,
                   four_robots=args.four_robots or args.all_nav2, all_nav2=args.all_nav2,
                   navigation_only=args.navigation_only,
                   lazy_arm_rgbd=args.lazy_arm_rgbd,
                   measure_idle_d2=args.measure_idle_d2,
                   waiting_fixture=args.waiting_fixture, waiting_plan_only=args.waiting_plan_only,
                   waiting_robot=args.waiting_robot,
                   dds_profile=args.dds_profile, benchmark_only=args.benchmark_only,
                   measure_stages=args.measure_stages, benchmark_seconds=args.benchmark_seconds or 60,
                   waiting_map=args.waiting_map.resolve(strict=True) if args.waiting_map else None)
        report['passed'] = True
    finally:
        (output / 'result.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
