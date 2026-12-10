"""Run one physical two-robot transport with an independent K0 capture."""
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import socket
import sqlite3
import subprocess
import sys
import time
from uuid import UUID, uuid4

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

import rclpy
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend([str(ROOT / 'tools/tests'), str(ROOT / 'src/ax_control/scripts')])

from check_w4_gazebo_recovery import stop_group, wait_for_static_costmap
from generate_b3_regions import T_WORLD_MAP, write_gazebo_bundle
import ros_test_domain
from arm_geometry import ARM_JOINTS, ArmGeometry
from ax_fleet_manager import group_model as gm
from ax_fleet_manager.task_store import TaskStore
from ax_interfaces.action import ExecuteLocalTask, ManipulateObject
from ax_interfaces.msg import ActuationState, GroupTaskList, LoadState, SafetyState, ToolHoldState
from ax_safety.b4.b4_risk_node import minimum_sector
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Path as NavigationPath
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from check_tool_attach import BOX_BELOW_TCP_M, BOX_SIZE_M, spawn_box
from check_k0_observations import compare, d1_expectations


STATE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
WORLD_MAP_X = -T_WORLD_MAP[0]
ROBOTS = ('robot_1', 'robot_2')
TASK_TOPIC = '/ax/dev/team_transport/transport_tasks'
CARGO = 'team_transport_box'
TRANSPORT_SHIFT = .90
INITIAL = {'robot_1': (-20.1, -3.25, .39), 'robot_2': (-20.1, -2.08, .27)}
TRAVEL = [.526120, .825143, -.101008, -.724135, 0.0]
STAND = [2.961905, -.503652, .798682, -.295030, 0.0]


def dump(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n', encoding='utf-8')
    return path


def prepare_inputs(output, first, second, deck_offset, source_targets, report, pose_stamp=None):
    arm = ArmGeometry()
    origin, orientation = first
    cargo_base, cargo_rotation = second

    def tcp(joints):
        return arm.frames(joints)['epick_tcp']

    normal = tcp(TRAVEL)[:3, 2]
    # From AX1's side of the cargo deck. The whole cube must fit after release.
    cargo_local = np.array([0.0, -.20, BOX_SIZE_M / 2 + BOX_BELOW_TCP_M + .002])
    cage = np.array(deck_offset) + cargo_local
    cargo_world = cargo_base + cargo_rotation.apply(cage)
    target = orientation.inv().apply(cargo_world - origin)
    lower, upper = (np.array(v)[:4] for v in zip(*(arm.limits[name] for name in ARM_JOINTS)))

    def solve(goal, seed):
        def error(q):
            frame = tcp([*q, 0.0])
            return np.r_[frame[:3, 3] - goal, frame[:3, 2] - normal]
        solution = least_squares(error, seed, bounds=(lower, upper), max_nfev=130)
        if np.linalg.norm(solution.fun) > .003:
            raise RuntimeError(f'No screened fixture pose for cargo deck point {goal.tolist()}')
        return solution.x.tolist() + [0.0]

    deck = solve(target, [.39, -1.12, .84, .28])
    unload_offset = np.array([0., .06, .012])
    unload_deck = solve(target + unload_offset, deck[:4])
    release_height = .035
    release = solve(target + [0, 0, release_height], deck[:4])
    high_z = target[2] + .58
    outside = solve([target[0], .49, high_z], [.77, .4, -.12, -.3])
    above = solve([target[0], target[1], high_z], [.39, -.48, .77, -.28])
    halfway = solve(target + [0, 0, .29], [.39, -.8, .72, .08])
    deck_entry = [outside, above, halfway]
    deck_exit = [halfway, above, outside]
    stand_up = solve(tcp(STAND)[:3, 3] + [0, 0, .12], STAND[:4])
    stand_release = solve(tcp(STAND)[:3, 3] + [0, 0, .035], STAND[:4])
    segments = ((TRAVEL, STAND), (STAND, stand_up), (stand_up, TRAVEL), (TRAVEL, outside),
                (outside, above), (above, halfway), (halfway, unload_deck), (halfway, release),
                (release, TRAVEL), (stand_up, stand_release), (stand_release, TRAVEL))
    screening = [arm.screen_path(a, b) for a, b in segments]
    report['arm_self_collision_screen'] = screening
    if not all(s['allowed'] for s in screening):
        raise RuntimeError('Fixture arm path failed the URDF self-collision screen')
    source_world = origin + orientation.apply(tcp(STAND)[:3, 3])
    dest_world = source_world + [TRANSPORT_SHIFT, 0.0, 0.0]
    receiver = dest_world + [-.04, -.16, 0.]
    for name, point, width, depth in (
        ('issue125_pick_stand', source_world, .26, .26),
        ('issue125_place_stand', receiver, .70, .60),
    ):
        # Isolated handoff fixture: a raised shelf at the box support plane and outside the wheel path.
        top = float(point[2] - BOX_BELOW_TCP_M - BOX_SIZE_M / 2 - .002)
        spawn_box(name, [float(point[0]), float(point[1]), top - .02], [width, depth, .04], True)
    spawn_box(CARGO, [float(source_world[0]), float(source_world[1]),
                     float(source_world[2] - BOX_BELOW_TCP_M)], [BOX_SIZE_M] * 3, False, mass=.25)

    def map_point(point):
        return (point + [WORLD_MAP_X, 0, 0]).tolist()

    def entry(operation, frame_id, point, q, path):
        limits = np.array([.24, .31, .31, .43, .43])
        elapsed = 250
        points = [dict(time_ms=elapsed, positions=list(q), velocities=[0.] * 5)]
        for goal in path:
            elapsed += max(1600, int(1500 * np.max(np.abs(np.array(goal) - q) / limits)))
            points.append(dict(time_ms=elapsed, positions=list(goal), velocities=[0.] * 5))
            q = goal
        points.append(dict(time_ms=elapsed + 1800, positions=list(q), velocities=[0.] * 5))
        return dict(object_id=CARGO, operation=operation, joint_names=ARM_JOINTS,
                    target=dict(frame_id=frame_id, position=list(point), orientation=[0, 0, 0, 1]),
                    start_positions=points[0]['positions'], points=points)

    root_id, task_id = 'exec-' + str(uuid4()), 'task-' + str(uuid4())
    cargo_frame = 'robot_2/cargo_link'
    candidates = (
        ('load_pick_and_stow', 'PICK_AND_STOW', (
            entry('PICK', 'map', map_point(source_world), TRAVEL, [STAND]),
            entry('PLACE', cargo_frame, cargo_local + [0, 0, release_height], STAND,
                  [stand_up, TRAVEL, *deck_entry, release]),
        )),
        ('unload_place', 'UNLOAD_AND_PLACE', (
            entry('PICK', cargo_frame, cargo_local + unload_offset, TRAVEL, [*deck_entry, unload_deck]),
            entry('PLACE', 'map', map_point(dest_world + [0, 0, .035]), unload_deck,
                  [*deck_exit, TRAVEL, stand_up, stand_release]),
        )),
    )
    trajectories, goal_inputs = {}, {}
    children = []
    stamp = {} if pose_stamp is None else {'sec': pose_stamp.sec, 'nanosec': pose_stamp.nanosec}
    for step, operation, entries in candidates:
        parent = gm.make_execution_id(root_id, step, operation, 0)
        inputs = {'budgets': []}
        for row in entries:
            child = gm.make_execution_id(root_id, step, row['operation'], 0)
            trajectories[child] = row
            children.append(child)
            obj = row['target']
            inputs[row['operation'].lower() + '_pose'] = {
                'header': {'frame_id': obj['frame_id'], 'stamp': stamp},
                'pose': {'position': dict(zip('xyz', obj['position'])), 'orientation': {'w': 1.0}},
            }
            inputs['budgets'].append(dict(budget_grant_id='budget-' + str(uuid4()),
                                           kind='GRASP_ATTEMPT', granted_attempts=1,
                                           time_budget_s=90.0, allowed_execution_ids=[child]))
        goal_inputs[parent] = inputs
    rest = dump(output / 'arm-profile.json', {'robot_1': {'approved': True, 'names': ARM_JOINTS,
                                                        'positions': TRAVEL, 'tolerance': .02}})
    paths = dump(output / 'trajectories.json', {'approved': True, 'executions': trajectories})
    goals = dump(output / 'a3-inputs.json', goal_inputs)
    cargo = dump(output / 'cargo.json', {CARGO: [BOX_SIZE_M] * 3})
    sample = json.loads((ROOT / 'src/ax_fleet_manager/config/dev_live.json').read_text(encoding='utf-8'))
    task = sample['tasks'][0]
    task.update(team_id='team_125', task_id=task_id, object_id=CARGO,
                root_execution_id=root_id, source_transfer_id='xfer-' + str(uuid4()),
                destination_transfer_id='xfer-' + str(uuid4()), input_source_id='issue125_fixture')
    sample['tasks'] = [task]
    sample['assignments'] = {task_id: dict(assignment_id='asg-' + str(uuid4()), assignment_generation=1,
                                          manipulator_robot_id=ROBOTS[0], transporter_robot_id=ROBOTS[1])}
    for shift, side in ((0., 'source'), (TRANSPORT_SHIFT, 'destination')):
        location = sample['catalog']['locations'][task[side + '_location_id']]
        location['wait_location_id'] = ''
        location['stop_poses'] = {
            role: {'x': float(point[0] + shift), 'y': float(point[1]), 'yaw': float(point[2])}
            for role, point in zip(('MANIPULATOR', 'TRANSPORTER'), source_targets)
        }
        location['pose'] = location['stop_poses']['MANIPULATOR'].copy()
    fixture = dump(output / 'd2-fixture.json', sample)
    box_destination = receiver - [0.0, 0.0, BOX_BELOW_TCP_M]
    placement = dump(output / 'placement.json', dict(approved=True, world='ax_test', map_revision=3,
        locations={task['destination_location_id']: dict(location_revision=task['destination_location_revision'],
            bounds_xyz=[[float(point-margin), float(point+margin)] for point, margin in
                        zip(box_destination, (.27, .22, .035))])}))
    report.update(task_id=task_id, root_execution_id=root_id, c4_execution_ids=children,
                  fixture_geometry=dict(deck=deck, above=above, source_tcp=source_world.tolist(),
                                        destination_tcp=dest_world.tolist(), cargo_tip=cargo_world.tolist()))
    return rest, paths, goals, cargo, fixture, placement


def run(output, report, stack):
    domain, lock = ros_test_domain.reserve_domain([131, 134, 138])
    stack.callback(ros_test_domain.release, lock)
    os.environ.update(ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'ax_issue125_{os.getpid()}',
                      ROS_HOME=str(output / 'ros'), RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', FASTRTPS_DEFAULT_PROFILES_FILE=str(
                          ROOT / 'src/ax_description/config/fastdds_localhost_4robots.xml'))
    if ros_test_domain.conflicting_nodes(domain, r'^(?!/ax_test_domain_probe$).*', 2):
        raise RuntimeError('The trial domain is occupied')
    report.update(domain=domain, partition=os.environ['GZ_PARTITION'], world='planned/ax_warehouse.world',
                  operating_approval=False, stages=[])
    processes = {}

    def process(label, *command):
        stream = stack.enter_context((output / f'{label}.log').open('w'))
        runner = subprocess.Popen(command, stdout=stream, stderr=stream, start_new_session=True)
        stack.callback(stop_group, runner)
        processes[label] = runner
        return runner

    def launch(label, *args):
        return process(label, 'ros2', 'launch', *args)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as address:
        address.bind(('127.0.0.1', 0))
        port = address.getsockname()[1]
    discovery = process('discovery', 'fast-discovery-server', '-i', '0', '-l', '127.0.0.1', '-p', str(port))
    time.sleep(.7)
    if discovery.poll() is not None:
        raise RuntimeError('DDS start failed')
    os.environ['ROS_DISCOVERY_SERVER'] = f'127.0.0.1:{port}'

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    stack.callback(rclpy.try_shutdown)
    node = rclpy.create_node('issue125_transport_coordinator')
    stack.callback(node.destroy_node)
    buffer = Buffer()
    TransformListener(buffer, node)
    gz = GazeboNode()
    latest = {r: {} for r in ROBOTS}
    poses, task_state = {}, {}

    def pose_event(message):
        for item in message.pose:
            if item.name in (*ROBOTS, CARGO):
                p, q = item.position, item.orientation
                poses[item.name] = (np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w]))

    for robot in ROBOTS:
        topic = f'/ax/{robot}/sim/battery_pose'
        assert gz.subscribe(Pose_V, topic, pose_event)
        stack.callback(gz.unsubscribe, topic)
        for label, msg, suffix, qos in (
            ('odom', Odometry, '/diff_drive_controller/odom', qos_profile_sensor_data),
            ('act', ActuationState, '/safety/actuation_state', STATE),
            ('b4', SafetyState, '/safety/state', STATE),
            ('load', LoadState, '/load/state', STATE),
            ('hold', ToolHoldState, '/manipulation/hold_state', STATE),
        ):
            node.create_subscription(msg, f'/ax/{robot}{suffix}',
                lambda data, k=label, r=robot: latest[r].update({k: data}), qos)
        node.create_subscription(Costmap, f'/ax/{robot}/local_costmap/costmap_raw',
            lambda data, r=robot: latest[r].update(costmap=data), qos_profile_sensor_data)
        node.create_subscription(NavigationPath, f'/ax/{robot}/plan',
            lambda data, r=robot: latest[r].update(path=data), qos_profile_sensor_data)
        for label, suffix in (('nav_cmd', 'nav/cmd_vel'), ('wheel_cmd', 'diff_drive_controller/cmd_vel')):
            node.create_subscription(TwistStamped, f'/ax/{robot}/{suffix}',
                lambda data, k=label, r=robot: latest[r].update({k: data}), qos_profile_sensor_data)
        for side in ('front', 'rear'):
            node.create_subscription(LaserScan, f'/ax/{robot}/sensors/{side}_lidar/scan_filtered',
                lambda data, k=side, r=robot: latest[r].update({k: data}), qos_profile_sensor_data)
    assert gz.subscribe(Pose_V, '/world/ax_test/dynamic_pose/info', pose_event)
    stack.callback(gz.unsubscribe, '/world/ax_test/dynamic_pose/info')
    node.create_subscription(GroupTaskList, TASK_TOPIC, lambda msg: task_state.update(data=msg), STATE)

    def wait(label, predicate, seconds=30):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.035)
            if predicate():
                report['stages'].append(label)
                print(label, flush=True)
                return
            aborted = [name for name, runner in processes.items() if runner.poll() not in (0, None)]
            if aborted:
                raise RuntimeError(f'{label}: process failed: {aborted}')
        raise TimeoutError(label)

    config = ROOT / 'src/ax_description/config'
    limits = yaml.safe_load((config / 'arm_joint_limits.yaml').read_text(encoding='utf-8'))['joint_limits']
    arm_limits = {'arm_joint_names': list(ARM_JOINTS)}
    for dest, src in (('arm_position_min_rad', 'min_position'), ('arm_position_max_rad', 'max_position'),
                      ('arm_max_velocity_rad_s', 'max_velocity'), ('arm_max_acceleration_rad_s2', 'max_acceleration')):
        arm_limits[dest] = [limits[n][src] for n in ARM_JOINTS]
    profiles = {ROBOTS[0]: {'/**/a4_safety_gate': {'ros__parameters': {
                    'travel_joint_names': list(ARM_JOINTS), 'travel_joint_positions': TRAVEL,
                    'travel_pose_tolerance_rad': .02}}, '/**/a4_protected_arm_server': {'ros__parameters': arm_limits}},
                ROBOTS[1]: {'/**/a4_safety_gate': {'ros__parameters': {'fixed_body_travel_verified': True}}}}
    args = []
    for robot, values in profiles.items():
        file = output / f'{robot}-a4.yaml'
        file.write_text(yaml.safe_dump(values), encoding='utf-8')
        args.append(f'{robot}={file}')
    ids = 'robot_ids:=' + ','.join(ROBOTS)
    regions, policy = write_gazebo_bundle(output, traffic_plan=True)
    launch('gazebo', 'ax_control', 'simulation.launch.py', ids, 'gui:=false', 'safety:=true',
           'safety_enable_simulation_drive:=true', 'safety_operational_permits_verified:=true',
           'safety_require_corridor_permit:=true', 'safety_travel_envelope_verified:=true',
           'safety_enable_simulation_arm:=true', 'safety_arm_operation_verified:=true',
           f'safety_fleet_tasks_topic:={TASK_TOPIC}', 'safety_robot_params_files:=' + ','.join(args))
    wait('Gazebo robots and both A4 nodes ready', lambda: all(r in poses and 'act' in latest[r] for r in ROBOTS), 90)
    arm = ActionClient(node, FollowJointTrajectory, '/ax/robot_1/arm_controller/follow_joint_trajectory')
    stack.callback(arm.destroy)
    controller = node.create_client(ListControllers, '/ax/robot_1/controller_manager/list_controllers')
    wait('Travel pose setup services available', lambda: controller.service_is_ready() and arm.server_is_ready(), 35)
    def running():
        check = controller.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, check, timeout_sec=.5)
        return check.done() and any(c.name == 'arm_controller' and c.state == 'active' for c in check.result().controller)
    wait('AX1 arm controller active', running)
    if any(latest[r]['act'].drive_allowed for r in ROBOTS):
        raise RuntimeError('Fixture setup requires locked drive')
    point = JointTrajectoryPoint(positions=TRAVEL)
    point.time_from_start.sec = 8
    trajectory = FollowJointTrajectory.Goal()
    trajectory.trajectory.joint_names = list(ARM_JOINTS)
    trajectory.trajectory.points = [point]
    arm_reply = arm.send_goal_async(trajectory)
    wait('AX1 travel pose request acknowledged', arm_reply.done)
    if not arm_reply.result().accepted:
        raise RuntimeError('Travel pose fixture setup was rejected')
    arm_result = arm_reply.result().get_result_async()
    wait('AX1 is tucked for drive', arm_result.done)
    if arm_result.result().status != 4:
        raise RuntimeError('Travel pose fixture did not complete')
    for robot, (x, y, z) in INITIAL.items():
        command = f'name: "{robot}" position {{x:{x} y:{y} z:{z}}} orientation {{w:1}}'
        reply = subprocess.run(['gz', 'service', '-s', '/world/ax_test/set_pose', '--reqtype', 'gz.msgs.Pose',
                                '--reptype', 'gz.msgs.Boolean', '--timeout', '4000', '--req', command],
                               check=True, capture_output=True, text=True, timeout=8)
        if 'data: true' not in reply.stdout:
            raise RuntimeError(f'Could not apply the isolated initial pose for {robot}')
        wait(f'{robot} initialized', lambda: math.dist(poses[robot][0][:2], (x, y)) < .05)

    launch('b1', 'ax_perception', 'sensors.launch.py', ids, 'process_cameras:=false')
    initial = ';'.join(f'{r}={poses[r][0][0] + WORLD_MAP_X},{poses[r][0][1]},{poses[r][1].as_euler("xyz")[2]}'
                       for r in ROBOTS)
    b2_ready = output / 'b2_ready.json'
    map_yaml = ROOT / 'src/ax_localization/maps/ax_warehouse/map.yaml'
    launch('b2', 'ax_localization', 'localization.launch.py', ids, f'initial_poses:={initial}',
           f'map:={map_yaml}', f'startup_report:={b2_ready}', 'startup_timeout:=100.0', 'scan:=auto')
    wait('Both B2 localization nodes active', lambda: b2_ready.is_file() and
         json.loads(b2_ready.read_text(encoding='utf-8'))['status'] == 'active', 110)
    launch('nav2', 'ax_navigation', 'navigation.launch.py', ids)
    for robot in ROBOTS:
        base = f'/ax/{robot}/lifecycle_manager_navigation'
        life = node.create_client(ManageLifecycleNodes, base + '/manage_nodes')
        state = node.create_client(Trigger, base + '/is_active')
        managed = [node.create_client(GetState, f'/ax/{robot}/{name}/get_state') for name in
                   ('controller_server', 'planner_server', 'bt_navigator')]
        wait(f'{robot} Nav2 lifecycle discovered', lambda: life.service_is_ready() and state.service_is_ready()
             and all(client.service_is_ready() for client in managed), 40)
        for _ in range(8):
            pending = state.call_async(Trigger.Request())
            try:
                wait(f'{robot} Nav2 status callback ready', pending.done, 2)
                break
            except TimeoutError:
                state.remove_pending_request(pending)
        else:
            raise RuntimeError(f'{robot} Nav2 lifecycle did not answer status')
        request = life.call_async(ManageLifecycleNodes.Request(command=0))
        wait(f'{robot} Nav2 lifecycle active', request.done, 70)
        if not request.result().success:
            raise RuntimeError(f'{robot} Nav2 activation failed')
        wait_for_static_costmap(node, f'/ax/{robot}', wait)

    def lookup(frame, child):
        try:
            return buffer.lookup_transform(frame, child, rclpy.time.Time()).transform
        except TransformException:
            return None

    wait('Live map poses and cargo transform available', lambda: all(lookup('map', r + '/base_link') for r in ROBOTS)
         and lookup('robot_2/base_link', 'robot_2/cargo_link'))
    cargo_tf = lookup('robot_2/base_link', 'robot_2/cargo_link').translation
    first_targets = []
    for r in ROBOTS:
        transform = lookup('map', r + '/base_link')
        t, q = transform.translation, transform.rotation
        first_targets.append((t.x, t.y, Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]))
    rest, paths, goals, cargo, fixture, placement = prepare_inputs(
        output, poses[ROBOTS[0]], poses[ROBOTS[1]], (cargo_tf.x, cargo_tf.y, cargo_tf.z), first_targets,
        report, node.get_clock().now().to_msg())
    wait('Pick object visible in Gazebo', lambda: CARGO in poses)
    initial_box = poses[CARGO][0].copy()
    report['object_initial_world'] = initial_box.tolist()
    store = output / 'd2.sqlite'
    TaskStore(store).close()
    launch('team', 'ax_task_executor', 'team_handoff.launch.py', ids,
           'retraction_duration_s:=14.0', 'retraction_timeout_s:=25.0',
           'pick_and_place_timeout_s:=95.0',
           'with_w3:=true', 'with_c4:=true', 'enable_pick_and_place:=true', 'enable_handoff_checks:=true',
           f'regions_file:={regions}', f'grant_policy_file:={policy}',
           f'corridor_database:={output / "d3.sqlite"}', f'fleet_tasks_topic:={TASK_TOPIC}',
           f'c4_verified_trajectories_file:={paths}', f'arm_retraction_profiles_file:={rest}',
           f'sim_cargo_geometry_file:={cargo}', 'sim_complete_cargo_geometry:=true',
           f'assignment_d2_store_path:={store}', 'assignment_fleet_source:=d2_dev_mixed:store')
    peers = [ActionClient(node, ExecuteLocalTask, f'/ax/{r}/executor/execute_local_task') for r in ROBOTS]
    peers.append(ActionClient(node, ManipulateObject, '/ax/robot_1/manipulation/execute'))
    for peer in peers:
        stack.callback(peer.destroy)
    wait('Both A3 action servers and the real C4 action server discovered',
         lambda: all(peer.server_is_ready() for peer in peers), 50)
    observations = output / 'k0.jsonl'
    observer = process('k0', sys.executable, str(ROOT / 'tools/check_k0_observations.py'),
                       'capture', str(observations), '--robots', *ROBOTS, '--seconds', '680')
    wait('Independent K0 stream ready', lambda: observations.is_file(), 10)
    d1_dir = output / 'd1'
    launch('d2', 'ax_fleet_manager', 'd2_live_dev.launch.py', ids, f'store_path:={store}',
           f'd1_store_dir:={d1_dir}', f'live_file:={fixture}', f'output_topic:={TASK_TOPIC}',
           f'a3_goal_inputs_file:={goals}', f'corridor_regions_file:={regions}',
           f'corridor_policy_file:={policy}', f'arm_retraction_profiles_file:={rest}',
           f'sim_placement_file:={placement}')

    def d2_admitted():
        with sqlite3.connect(store.as_uri() + '?mode=ro', uri=True) as db:
            exists = db.execute('SELECT 1 FROM tasks WHERE task_id = ?', (report['task_id'],)).fetchone()
        if not exists and '[ERROR] [d2_dev_live-' in (output / 'd2.log').read_text(encoding='utf-8'):
            raise RuntimeError('D2 failed during startup. See d2.log.')
        return bool(exists)

    wait('D2 admitted the physical transport fixture', d2_admitted, 45)
    last_message = None
    last_read = 0.
    progress = []
    drive_trace = []
    report['task_progress'] = progress

    def observe_task():
        nonlocal last_message, last_read
        wall = time.monotonic()
        if wall - last_read < .4:
            return False
        last_read = wall
        with sqlite3.connect(store.as_uri()+'?mode=ro', uri=True, timeout=.1) as db:
            row = db.execute('SELECT state_json FROM tasks WHERE task_id=?', (report['task_id'],)).fetchone()
        if not row:
            return False
        state = json.loads(row[0])
        phase = state['task_state']
        steps = {key: (value['status'], value.get('goal_uuid'), value.get('error_code'))
                 for key, value in state['steps'].items()}
        current = (phase, state.get('transfer_state'), state.get('inhibit'), steps)
        if current != last_message:
            report['last_task'] = state
            progress.append(dict(wall_s=wall, state=phase, transfer=state['transfer_state'],
                                 inhibit=state['inhibit'], positions={k: v[0].tolist() for k, v in poses.items()},
                                 steps={key: value[0] for key, value in steps.items() if value[0] != 'PENDING'}))
            print(phase, state.get('transfer_state'), state.get('inhibit'),
                  {key: value[0] for key, value in steps.items() if value[0] != 'PENDING'}, flush=True)
            last_message = current
        if phase == gm.TASK_RUNNING and state['transfer_state'] == gm.TRANSFER_UNLOCKED:
            trace = {'wall_s': wall}
            for robot, values in latest.items():
                if 'b4' not in values or 'act' not in values:
                    continue
                risk, act = values['b4'], values['act']
                trace[robot] = dict(reason=risk.reason_code, allow_rotate=risk.allow_rotate,
                    blocks=list(act.block_reasons), actual_motion=[act.linear_speed, act.angular_speed],
                    xyz=poses[robot][0].tolist(), yaw=poses[robot][1].as_euler('xyz')[2])
                for side in ('front', 'rear'):
                    if side in values:
                        trace[robot][side] = minimum_sector(values[side], 0., math.radians(30))
                for key in ('nav_cmd', 'wheel_cmd'):
                    if key in values:
                        cmd = values[key].twist
                        trace[robot][key] = [cmd.linear.x, cmd.angular.z]
            drive_trace.append(trace)
        if phase in (gm.TASK_FAILED, gm.TASK_CANCELED) or state.get('inhibit'):
            raise RuntimeError(f'D2 route fault: {phase}, {state.get("inhibit")}, {steps}')
        return phase == gm.TASK_COMPLETED

    try:
        wait('D2 completed one end-to-end Gazebo transport', observe_task, 550)
        wait('Final observations delivered', lambda: time.monotonic() - last_read >= .5, 2)
    finally:
        report['last_inputs'] = {r: dict(
            drive=data['act'].drive_allowed, arm=data['act'].arm_allowed, blocks=list(data['act'].block_reasons),
            b4=data['b4'].reason_code if 'b4' in data else None,
            load=data['load'].state if 'load' in data else None,
            hold=data['hold'].state if 'hold' in data else None,
        ) for r, data in latest.items() if 'act' in data}
        report['last_poses'] = {k: v[0].tolist() for k,v in poses.items()}
        dump(output / 'drive_trace.json', drive_trace)
        for robot, data in latest.items():
            if 'costmap' in data:
                costmap = data['costmap']
                metadata = costmap.metadata
                pos = metadata.origin.position
                dump(output / f'{robot}-costmap.json', dict(
                    frame=costmap.header.frame_id, resolution=metadata.resolution, x=pos.x, y=pos.y,
                    width=metadata.size_x, height=metadata.size_y, costs=list(costmap.data)))
            if 'path' in data:
                dump(output / f'{robot}-path.json', [[p.pose.position.x, p.pose.position.y]
                     for p in data['path'].poses])
        report['k0_recorded'] = observations.stat().st_size if observations.exists() else 0
        if observations.exists():
            actual = [json.loads(line) for line in observations.read_text(encoding='utf-8').splitlines()]
            journals = [file for file in d1_dir.glob('robot_*') if file.suffix in ('.sqlite', '.sqlite3')]
            expected = d1_expectations(journals)
            report['k0_nav2'] = compare(actual, expected) if expected else {'verdict': 'INCONCLUSIVE'}
    moved = float(np.linalg.norm(poses[CARGO][0] - initial_box))
    report['object_moved_m'] = moved
    expected = d1_expectations([p for p in d1_dir.iterdir() if p.suffix in ('.sqlite', '.sqlite3')])
    with sqlite3.connect(store.as_uri() + '?mode=ro', uri=True) as db:
        dispatches = db.execute(
            "SELECT robot_id, goal_uuid FROM dispatches WHERE task_id=? "
            "AND operation!='NAVIGATE_TO' AND status='SUCCEEDED' ORDER BY rowid", (report['task_id'],))
        for robot, uuid in dispatches:
            expected.append(dict(kind='a3', robot=robot, goal_uuid=UUID(uuid).hex, status=4))
    for child in report['c4_execution_ids']:
        attempt = next(row for row in actual if row['kind'] == 'c4_attempt' and row['execution_id'] == child)
        expected.append({key: attempt[key] for key in ('kind', 'robot', 'goal_uuid', 'execution_id')})
        expected.append(dict(kind='c4', robot='robot_1', goal_uuid=attempt['goal_uuid'], status=4))
    expected.extend([dict(kind='attach_transition', robot='robot_1', object_id=CARGO, attached=value)
                     for value in (True, False, True, False)])
    expected.append(dict(kind='cargo_load', robot='robot_2', object_id=CARGO, state=LoadState.STOWED,
                         valid=True, contact=True, in_zone=True))
    expected.append(dict(kind='cargo_load', robot='robot_2', object_id=CARGO, state=LoadState.EMPTY, valid=True))
    dump(output / 'k0-expected.json', expected)
    report['k0_full'] = compare(actual, expected)
    if moved < .50 or report['k0_full']['verdict'] != 'MATCH':
        raise RuntimeError('Physical movement or independent observation assertion did not pass')
    report['passed'] = True


if __name__ == '__main__':
    folder = Path(sys.argv[1])
    folder.mkdir(parents=True)
    result = {'passed': False}
    try:
        with ExitStack() as scope:
            run(folder, result, scope)
    except BaseException as error:
        result['error'] = str(error)
        raise
    finally:
        dump(folder / 'result.json', result)
