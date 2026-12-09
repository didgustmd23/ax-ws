"""Compose the team's Gazebo development nodes using a shared map and task topic."""

import hashlib
import json
from math import cos, sin
import os
from pathlib import Path
import subprocess
import sys
from tempfile import mkdtemp
from time import monotonic

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


TASK_TOPIC = '/ax/dev/team_sim/fleet_tasks'
OPTIONS = {
    'robot_ids': 'robot_1,robot_2,robot_3,robot_4',
    'gui': 'false',
    'initial_poses': '',
    'map_yaml': '',
    'map_revision': '3',
    'b2_anomaly_model_file': '',
    'b2_diagnostics_dir': '',
    'a4_diagnostic_models_json': '{}',
    'record_a4_diagnostics': 'false',
    'state_dir': '',
    'live_file': '',
    'regions_file': '',
    'grant_policy_file': '',
    'arm_retraction_profiles_file': '',
    'a3_goal_inputs_file': '',
    'c4_verified_trajectories_file': '',
    'sim_cargo_geometry_file': '',
    'sim_placement_file': '',
    'safety_robot_params_files': '',
    'enable_sim_drive': 'false',
    'enable_sim_arm': 'false',
    'execute_post_contact': 'false',
    'transporter_first_at_destination': 'false',
    'c1_weights': 'auto',
    'c1_python': 'auto',
    'c1_robot_id': 'robot_1',
    'b3_weights': '',
    'b3_robot_id': 'robot_2',
    'c2_params_file': '',
    'gazebo_surface_evidence_dir': '',
    'gazebo_candidate_drafts_dir': '',
    'c3_ranking_model_dir': '',
    'gazebo_association_boxes': '',
    'intake_file': '',
    'gazebo_receipt_profile': '',
    'auto_gazebo_profiles': 'false',
    'intake_assignments_file': '',
    'console_port': '18780',
    'eta_model_dir': '',
    'eta_catalog_file': '',
    'e1_team_id': 'team_dev',
    'e1_model_id': '',
    'e1_predicates_json': '{}',
    'agent_keystore': '',
    'agent_mode': 'advisory',
    'agent_plant_enclave': '',
    'd4_budget_store': '',
    'k0_seconds': '0',
}


def share(package):
    return Path(get_package_share_directory(package))


def launch_file(package, name, **arguments):
    source = PythonLaunchDescriptionSource(str(share(package) / 'launch' / name))
    return GroupAction([IncludeLaunchDescription(source, launch_arguments=arguments.items())])


def after_localization(context, report, deadline, actions):
    if report.exists():
        try:
            status = json.loads(report.read_text(encoding='utf-8'))['status']
        except (OSError, ValueError, KeyError):
            status = None
        if status == 'active':
            return actions
        if status == 'failed':
            raise RuntimeError(f'Localization startup failed. See {report}')
    if monotonic() >= deadline:
        raise RuntimeError(f'Localization readiness timed out. See {report}')
    return [TimerAction(period=.5, actions=[OpaqueFunction(
        function=after_localization, args=[report, deadline, actions])])]


def warehouse_initial_poses(map_yaml, robots, revision):
    catalog = share('ax_description') / 'config/worlds.yaml'
    worlds = yaml.safe_load(catalog.read_text(encoding='utf-8'))['worlds']
    positions = worlds['planned/ax_warehouse.world']['spawn_positions']
    info = yaml.safe_load(map_yaml.with_name('map_info.yaml').read_text(encoding='utf-8'))
    if str(info['map_revision']) != revision:
        raise ValueError('map_revision must match the installed warehouse map')
    transform = info['T_world_map']['initial']
    tx, ty, yaw = (transform[key] for key in ('x_m', 'y_m', 'yaw_rad'))
    c, s = cos(yaw), sin(yaw)
    poses = []
    for robot in robots:
        x, y = positions[int(robot.rsplit('_', 1)[1]) - 1]
        dx, dy = x - tx, y - ty
        poses.append(f'{robot}={c * dx + s * dy:.6f},{-s * dx + c * dy:.6f},{-yaw:.6f}')
    return ';'.join(poses)


def gazebo_route_files(directory, options):
    regions, policy = options['regions_file'], options['grant_policy_file']
    if regions or policy:
        if not (regions and policy):
            raise ValueError('Provide both regions_file and grant_policy_file')
        return regions, policy
    if options['map_yaml'] or options['map_revision'] != '3':
        return '', ''
    from importlib.util import module_from_spec, spec_from_file_location

    generator = spec_from_file_location('generate_b3_regions', Path(__file__).with_name('generate_b3_regions.py'))
    module = module_from_spec(generator)
    generator.loader.exec_module(module)
    return tuple(map(str, module.write_gazebo_bundle(directory, traffic_plan=True)))


def gazebo_intake_files(directory, profile_file, template_file):
    profile = yaml.safe_load(Path(profile_file).read_text(encoding='utf-8'))
    live = json.loads(template_file.read_text(encoding='utf-8'))
    catalog = live['catalog']
    if (profile.get('simulation_only') is not True or profile.get('world') != 'ax_test'
            or profile.get('map_revision') != catalog['map_revision']):
        raise ValueError('Generated receipt configuration requires the warehouse development map')
    zones = sorted(profile['zones'])
    default_destinations = {'station_src': 'station_dst', 'station_src_b': 'station_dst_b'}
    destinations = profile.get('destination_rules')
    if destinations is None:
        destinations = {zone: default_destinations[zone] for zone in zones if zone in default_destinations}
    locations = catalog['locations']
    if (not zones or not isinstance(destinations, dict) or set(destinations) != set(zones)
            or any(zone not in locations for zone in zones)
            or any(target not in locations or target in zones for target in destinations.values())):
        raise ValueError('Each receipt location needs a distinct registered destination rule')
    for zone in zones:
        location = locations[zone]
        if location['purpose'] == 'WAIT':
            raise ValueError('A waiting location cannot be used for intake')
        if location['purpose'] != 'RECEIPT':
            location['purpose'] = 'RECEIPT'
            location['location_revision'] += 1
    catalog['catalog_id'] = 'd2_gazebo_receipt_catalog'
    live.update(fixture_id='gazebo_receipt_empty_start', tasks=[], assignments={},
                note='Rev3 Gazebo intake using the registered development stop poses.')
    intake = {'catalog': catalog, 'receipt': {
        'receipt_zones': zones, 'destination_rules': destinations,
        'min_identity_confidence': .8, 'max_observation_age_s': 2.}}
    directory.mkdir(parents=True, exist_ok=True)
    intake_file, live_file = directory / 'intake.json', directory / 'live.json'
    for path, value in ((intake_file, intake), (live_file, live)):
        path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    return str(intake_file), str(live_file)


def record_configuration(directory, options, map_yaml, initial_poses, diagnostic_models, eta,
                         control_records, localization_report, capture):
    inputs = {key: options[key] for key in (
        'c1_weights', 'b3_weights', 'b2_anomaly_model_file', 'regions_file', 'grant_policy_file',
        'live_file', 'intake_file', 'gazebo_receipt_profile', 'gazebo_association_boxes', 'c2_params_file',
        'intake_assignments_file', 'arm_retraction_profiles_file', 'a3_goal_inputs_file',
        'c4_verified_trajectories_file', 'sim_cargo_geometry_file', 'sim_placement_file') if options[key]}
    inputs.update({'map_yaml': map_yaml, 'map_info': Path(map_yaml).with_name('map_info.yaml'),
                   'gazebo_world': share('ax_description') / 'worlds/planned/ax_warehouse.world'})
    map_file = Path(map_yaml)
    map_document = yaml.safe_load(map_file.read_text(encoding='utf-8'))
    if isinstance(map_document, dict) and isinstance(map_document.get('image'), str):
        inputs['map_image'] = map_file.parent / map_document['image']
    if eta:
        inputs['eta_catalog'] = eta['eta_catalog_file']
    for model in ('eta_model_dir', 'c3_ranking_model_dir'):
        if options[model]:
            for filename in ('meta.json', 'model.json'):
                inputs[f'{model}/{filename}'] = Path(options[model]) / filename
    inputs.update({f'a4_diagnostic/{robot}': path for robot, path in diagnostic_models.items()})
    for entry in options['safety_robot_params_files'].split(','):
        robot, separator, path = entry.partition('=')
        if separator and path:
            inputs[f'a4_safety/{robot}'] = path

    files = {}
    for label, path in inputs.items():
        path = Path(path).expanduser().resolve()
        digest = None
        if path.is_file():
            with path.open('rb') as handle:
                digest = hashlib.file_digest(handle, 'sha256').hexdigest()
        files[label] = {'path': str(path), 'sha256_at_start': digest}
    predicates = json.dumps(json.loads(options['e1_predicates_json']), sort_keys=True, separators=(',', ':'))
    launch_config = {key: options[key] for key in (
        'robot_ids', 'gui', 'map_revision', 'c1_robot_id', 'c1_python', 'b3_robot_id', 'auto_gazebo_profiles',
        'enable_sim_drive', 'enable_sim_arm', 'execute_post_contact', 'transporter_first_at_destination',
        'agent_mode', 'e1_team_id', 'e1_model_id', 'k0_seconds')}
    launch_config.update(initial_poses=initial_poses, security_enabled=bool(options['agent_keystore']),
                         predicates_sha256=hashlib.sha256(predicates.encode()).hexdigest())
    environment = {key: os.environ[key] for key in (
        'GALLIUM_DRIVER', 'MESA_D3D12_DEFAULT_ADAPTER_NAME', 'RMW_IMPLEMENTATION', 'AX_SIM_LOW_LOAD_PROFILE',
        'AX_SIM_PHYSICS_STEP_MS', 'AX_SIM_CLOCK_MAX_HZ', 'AX_SIM_LIDAR_RATE_HZ', 'AX_SIM_CAMERA_WIDTH',
        'AX_SIM_CAMERA_RATE_HZ', 'AX_SIM_LAZY_CAMERAS', 'AX_SIM_SERIAL_POSTUPDATES',
        'AX_SIM_AX1_SPEED_WHEEL_SLIP', 'AX_SIM_WHEEL_SLIP1') if key in os.environ}
    output = {'localization_report': str(localization_report),
              'navigation_report': str(directory / 'navigation_startup.json'),
              'k0_observations': str(capture) if capture else None,
              'a4_diagnostics': str(control_records) if control_records else None,
              'b2_diagnostics': options['b2_diagnostics_dir'] or None}
    path = directory / 'configuration.json'
    path.write_text(json.dumps({'launch': launch_config, 'inputs': files, 'simulation_environment': environment,
                                'outputs': output}, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def configure(context):
    from ax_fleet_manager.task_store import TaskStore

    options = {key: LaunchConfiguration(key).perform(context) for key in OPTIONS}
    repository = Path(__file__).resolve().parents[1]
    if options['c1_weights'] == 'auto':
        checkpoint = repository / 'vision_models/box_w4_textured/weights/last.pt'
        options['c1_weights'] = str(checkpoint) if checkpoint.is_file() else ''
    elif options['c1_weights'] == 'off':
        options['c1_weights'] = ''
    if options['c1_python'] == 'auto':
        interpreter = repository / '.venv-vision/bin/python'
        options['c1_python'] = str(interpreter) if interpreter.is_file() else ''
    ids = options['robot_ids']
    robots = ids.split(',')
    models = {'robot_1': 'AX_1', 'robot_2': 'AX_2', 'robot_3': 'AX_1', 'robot_4': 'AX_2'}
    if not robots or len(set(robots)) != len(robots) or any(robot not in models for robot in robots):
        raise ValueError('robot_ids must list unique robot_1 through robot_4')
    if options['map_yaml'] and not options['initial_poses']:
        raise ValueError('A custom map_yaml requires initial_poses in that map frame')
    directory = (Path(options['state_dir']).expanduser().resolve() if options['state_dir']
                 else Path(mkdtemp(prefix='ax-team-sim-')))
    directory.mkdir(parents=True, exist_ok=True)
    run_records = Path(mkdtemp(prefix='run-', dir=directory))
    if options['auto_gazebo_profiles'] == 'true':
        robot = options['c1_robot_id']
        if (options['map_yaml'] or options['map_revision'] != '3' or robot not in robots
                or models[robot] != 'AX_1' or not options['c1_weights']):
            raise ValueError('Automatic Gazebo profiles require the stock rev3 world and an AX_1 detector')
        profile_parent = Path(mkdtemp(prefix='profiles-', dir=directory))
        profiles = profile_parent / 'generated'
        generator = Path(__file__).with_name('prepare_gazebo_team_profiles.py')
        generated = subprocess.run([sys.executable, str(generator), str(profiles), '--robot', robot],
                                   capture_output=True, text=True)
        if generated.returncode:
            raise RuntimeError(f'Gazebo profile preparation failed: {generated.stderr.strip()}')
        for key, filename in (('gazebo_receipt_profile', 'receipt.yaml'),
                              ('gazebo_association_boxes', 'association.yaml'), ('c2_params_file', 'c2.yaml')):
            if not options[key]:
                options[key] = str(profiles / filename)
    drive = options['enable_sim_drive'] == 'true'
    arm = options['enable_sim_arm'] == 'true'
    generate_intake = bool(options['gazebo_receipt_profile'] and not options['intake_file'])
    if generate_intake and options['live_file']:
        raise ValueError('An explicit live catalog requires its matching intake file')
    if options['execute_post_contact'] == 'true' and not arm:
        raise ValueError('Post-contact execution requires simulated arm motion')
    if options['transporter_first_at_destination'] == 'true' and not (arm and drive):
        raise ValueError('Sequential approach requires simulated drive and live handoff observation')
    if options['intake_assignments_file'] and not (
            arm and drive and (options['intake_file'] or generate_intake)):
        raise ValueError('Prepared intake assignment requires simulated drive, arm and intake')
    handoff_files = ('arm_retraction_profiles_file', 'a3_goal_inputs_file',
                     'c4_verified_trajectories_file', 'sim_cargo_geometry_file', 'sim_placement_file')
    if (arm or any(options[key] for key in handoff_files)) and not (
            arm and drive and (options['live_file'] or generate_intake) and all(options[key] for key in handoff_files)):
        raise ValueError('Real Gazebo handoff requires the complete drive and handoff configuration')
    if options['c2_params_file'] and not options['c1_weights']:
        raise ValueError('C2 requires C1 weights for the same RGB-D stream')
    association_boxes = options['gazebo_association_boxes']
    if (options['gazebo_surface_evidence_dir'] or association_boxes) and (
            not options['c2_params_file'] or models.get(options['c1_robot_id']) != 'AX_1'):
        raise ValueError('Gazebo surface evidence requires C2 on an active AX_1 camera')
    if association_boxes and (options['map_yaml'] or options['map_revision'] != '3'
                              or not (options['intake_file'] or generate_intake)):
        raise ValueError('Gazebo box association requires the rev3 warehouse and D2 intake')
    if options['gazebo_receipt_profile'] and (options['map_yaml'] or options['map_revision'] != '3'):
        raise ValueError('Gazebo receipt requires the rev3 warehouse')
    if options['c1_weights'] and options['c1_robot_id'] not in robots:
        raise ValueError('C1 robot must be in robot_ids')
    if options['b3_weights'] and options['b3_robot_id'] not in robots:
        raise ValueError('B3 robot must be in robot_ids')
    diagnostic_models = json.loads(options['a4_diagnostic_models_json'])
    if (not isinstance(diagnostic_models, dict) or set(diagnostic_models) - set(robots)
            or not all(isinstance(path, str) and Path(path).is_file() for path in diagnostic_models.values())):
        raise ValueError('A4 diagnostic models must map active robot IDs to model files')
    b2_diagnostics = options['b2_diagnostics_dir']
    if b2_diagnostics:
        Path(b2_diagnostics).mkdir(parents=True, exist_ok=True)
    record_control = options['record_a4_diagnostics'] == 'true'
    control_records = Path(mkdtemp(prefix='control-diagnostics-', dir=directory)) if record_control else None
    camera_robots = sorted({options[robot_key] for model_key, robot_key in (
        ('c1_weights', 'c1_robot_id'), ('b3_weights', 'b3_robot_id')) if options[model_key]})
    keystore = options['agent_keystore']
    plant_enclave = options['agent_plant_enclave']
    security = {}
    if plant_enclave and not keystore:
        raise ValueError('A plant security enclave requires the same keystore as the Agents')
    if keystore:
        keystore = Path(keystore).expanduser().resolve(strict=True)
        security = {'ROS_SECURITY_KEYSTORE': str(keystore), 'ROS_SECURITY_ENABLE': 'true',
                    'ROS_SECURITY_STRATEGY': 'Enforce'}
        names = [f'/ax/team_sim/{agent}' for agent in
                 ('central', 'd4', *robots)]
        if plant_enclave:
            parts = plant_enclave.lstrip('/').split('/')
            if (not plant_enclave.startswith('/') or any(not part or part in ('.', '..') for part in parts)
                    or plant_enclave == '/ax/team_sim' or plant_enclave.startswith('/ax/team_sim/')):
                raise ValueError('The plant needs a separate fully-qualified security enclave')
            names.append(plant_enclave)
        for name in names:
            enclave = keystore / 'enclaves' / name.lstrip('/')
            if not all((enclave / name).is_file() for name in
                       ('cert.pem', 'key.pem', 'permissions.p7s', 'governance.p7s')):
                raise ValueError(f'Incomplete ROS security enclave: {enclave}')

    def agent_security(agent):
        if not security:
            return {}
        name = f'/ax/team_sim/{agent}'
        return dict(additional_env={**security, 'ROS_SECURITY_ENCLAVE_OVERRIDE': name},
                    ros_arguments=['--enclave', name])

    fleet_share = share('ax_fleet_manager')
    if generate_intake:
        options['intake_file'], options['live_file'] = gazebo_intake_files(
            directory / 'receipt_config', options['gazebo_receipt_profile'],
            fleet_share / 'config/dev_live.json')
    if association_boxes:
        if not options['gazebo_surface_evidence_dir']:
            evidence = directory / 'surface_evidence'
            evidence.mkdir(exist_ok=True)
            options['gazebo_surface_evidence_dir'] = str(evidence)
        if not options['gazebo_candidate_drafts_dir']:
            options['gazebo_candidate_drafts_dir'] = str(directory / 'candidate_drafts')
    route_dir = Path(mkdtemp(prefix='routes-', dir=directory))
    options['regions_file'], options['grant_policy_file'] = gazebo_route_files(route_dir, options)
    if drive and not all(options[key] for key in ('regions_file', 'grant_policy_file',
                                                   'safety_robot_params_files')):
        raise ValueError('Gazebo drive requires regions, grants and robot safety profiles')
    d2_store = directory / 'd2.sqlite'
    TaskStore(d2_store).close()
    report = run_records / 'localization_startup.json'
    map_revision = options['map_revision']
    warehouse_map = share('ax_localization') / 'maps/ax_warehouse/map.yaml'
    map_yaml = options['map_yaml'] or str(warehouse_map)
    initial_poses = options['initial_poses'] or warehouse_initial_poses(warehouse_map, robots, map_revision)
    eta_parameters = {}
    if options['eta_model_dir']:
        catalog = (options['eta_catalog_file'] or options['live_file'] or options['intake_file']
                   or str(fleet_share / 'config/dev_live.json'))
        eta_parameters = {'eta_store': str(d2_store), 'eta_model_dir': options['eta_model_dir'],
                          'eta_catalog_file': catalog}

    localization_arguments = [f'robot_ids:={ids}', f'map:={map_yaml}', f'initial_poses:={initial_poses}',
                              f'startup_report:={report}', 'startup_timeout:=100.0']
    for name, value in (('anomaly_model_file', options['b2_anomaly_model_file']),
                        ('health_diagnostics', b2_diagnostics)):
        if value:
            localization_arguments.append(f'{name}:={value}')
    plant_environment = {**security, 'ROS_SECURITY_ENCLAVE_OVERRIDE': plant_enclave} if plant_enclave else {}
    actions = [SetEnvironmentVariable(key, value) for key, value in plant_environment.items()] + [
        launch_file('ax_control', 'simulation.launch.py', robot_ids=ids, gui=options['gui'],
                    world='planned/ax_warehouse.world',
                    safety='true', safety_fleet_tasks_topic=TASK_TOPIC,
                    safety_enable_simulation_drive=options['enable_sim_drive'],
                    safety_enable_simulation_arm=options['enable_sim_arm'],
                    safety_operational_permits_verified=str(drive).lower(),
                    safety_require_corridor_permit=str(drive).lower(),
                    safety_travel_envelope_verified=str(drive).lower(),
                    safety_arm_operation_verified=str(arm).lower(),
                    safety_robot_params_files=options['safety_robot_params_files']),
        launch_file('ax_perception', 'sensors.launch.py', robot_ids=ids,
                    process_cameras=str(bool(camera_robots)).lower(),
                    camera_robot_ids=','.join(camera_robots),
                    lazy_rgb='true', lazy_arm_rgbd='true'),
        # B2 preflight waits on the ROS graph. Run it in its own launch process so
        # Gazebo and the robot state publishers can start while preflight waits.
        TimerAction(period=5., actions=[ExecuteProcess(
            cmd=['ros2', 'launch', 'ax_localization', 'localization.launch.py', *localization_arguments],
            output='screen')]),
        GroupAction([Node(package='ax_operations_console', executable='operations_console',
                          name='ax_operations_console', output='screen',
                          remappings=[('/ax/dev/d2_mock/fleet_tasks', TASK_TOPIC)],
                          parameters=[{'use_sim_time': True, 'topics_profile': 'dev',
                                       'map_yaml': map_yaml, 'port': int(options['console_port']),
                                       **eta_parameters}])]),
        Node(package='ax_e1', executable='central_planner', output='screen',
             **agent_security('central'),
             remappings=[(f'/ax/fleet/agent/{suffix}', f'/ax/dev/team_sim/agent/{suffix}')
                         for suffix in ('snapshot', 'receive_state', 'decision',
                                        'agent_central/plan', 'agent_central/reasoning_state')],
             parameters=[{'use_sim_time': True, 'team_id': options['e1_team_id'],
                          'model_id': options['e1_model_id'],
                          'predicates_json': options['e1_predicates_json']}]),
    ]
    actions.extend(Node(package='ax_safety', executable='control_diagnostics', namespace=f'/ax/{robot}',
                        output='log', parameters=[{'use_sim_time': True, 'robot_id': robot,
                                                  'model_file': diagnostic_models.get(robot, ''),
                                                  'record_file': str(control_records / f'{robot}.jsonl')
                                                  if control_records is not None else ''}])
                   for robot in robots if record_control or robot in diagnostic_models)
    perception = []
    if options['c1_weights']:
        robot = options['c1_robot_id']
        camera = 'arm_rgbd' if models[robot] == 'AX_1' else 'front_rgbd'
        perception.append(launch_file('ax_perception', 'c1_detection.launch.py',
                                   robot_id=robot, weights=options['c1_weights'], camera=camera,
                                   python_executable=options['c1_python']))
        if options['c2_params_file']:
            perception.append(Node(package='ax_perception', executable='c2_surface_node.py',
                                namespace=f'/ax/{robot}', output='screen',
                                parameters=[options['c2_params_file'], {'use_sim_time': True}]))
    if options['b3_weights']:
        perception.append(launch_file(
            'ax_perception', 'c1_detection.launch.py', role='b3', robot_id=options['b3_robot_id'],
            weights=options['b3_weights'], camera='front_rgbd', python_executable=options['c1_python']))

    ready = [
        launch_file('ax_navigation', 'navigation.launch.py', robot_ids=ids),
        ExecuteProcess(cmd=[sys.executable, str(Path(__file__).with_name('activate_team_navigation.py')),
                            str(run_records / 'navigation_startup.json'), *robots], output='screen'),
        *perception,
        launch_file('ax_task_executor', 'team_handoff.launch.py', robot_ids=ids,
                    robot_models=','.join(models[robot] for robot in robots), map_revision=map_revision,
                    with_w3='true', with_c4=str(arm).lower(), fleet_tasks_topic=TASK_TOPIC,
                    regions_file=options['regions_file'], grant_policy_file=options['grant_policy_file'],
                    corridor_database=str(directory / 'd3.sqlite'),
                    assignment_d2_store_path=str(d2_store), assignment_fleet_source='d2_dev_mixed:store',
                    enable_pick_and_place=str(arm).lower(), enable_handoff_checks=str(arm).lower(),
                    gazebo_surface_evidence_dir=options['gazebo_surface_evidence_dir'],
                    gazebo_candidate_drafts_dir=options['gazebo_candidate_drafts_dir'],
                    c3_ranking_model_dir=options['c3_ranking_model_dir'],
                    gazebo_association_boxes=association_boxes,
                    gazebo_association_map_info=str(warehouse_map.with_name('map_info.yaml'))
                    if association_boxes else '',
                    reload_verified_trajectories=str(bool(options['intake_assignments_file'])).lower(),
                    execute_post_contact=options['execute_post_contact'],
                    sim_complete_cargo_geometry=str(arm).lower(),
                    **{key: options[key] for key in handoff_files
                       if key not in ('a3_goal_inputs_file', 'sim_placement_file')}),
        Node(package='ax_d4', executable='d4_team_advisory', output='screen',
             **agent_security('d4'),
             parameters=[{'use_sim_time': True, 'robot_ids': robots, 'tasks_topic': TASK_TOPIC,
                          'team_id': options['e1_team_id'],
                          'agent_mode': options['agent_mode'],
                          'predicates_json': options['e1_predicates_json'],
                          'database': str(directory / 'advisory.sqlite'),
                          'd3_store': str(directory / 'd3.sqlite'),
                          'budget_store': options['d4_budget_store'],
                          'd2_store': str(d2_store)}]),
        Node(package='ax_d4', executable='d4_main', output='log',
             parameters=[{'robot_ids': robots}],
             additional_env={'AX_D4_LEDGER_PATH': str(directory / 'robot_status.sqlite3')}),
    ]
    capture = None
    if float(options['k0_seconds']) > 0:
        observer = Path(__file__).with_name('check_k0_observations.py')
        capture = Path(mkdtemp(prefix='k0-', dir=directory)) / 'observations.jsonl'
        actions.append(ExecuteProcess(cmd=[sys.executable, str(observer), 'capture', str(capture),
                                          '--robots', *robots, '--seconds', options['k0_seconds']],
                                      output='screen'))
    ready.extend(Node(package='ax_e1', executable='robot_advisory', name=f'e2_{robot}',
                      output='screen', parameters=[{'use_sim_time': True, 'robot_id': robot}],
                      **agent_security(robot))
                 for robot in robots)
    if options['gazebo_receipt_profile']:
        ready.append(Node(package='ax_fleet_manager', executable='d2_gazebo_receipt', output='screen',
                          parameters=[{'use_sim_time': True, 'profile': options['gazebo_receipt_profile'],
                                       'intake_file': options['intake_file'],
                                       'map_info': str(warehouse_map.with_name('map_info.yaml'))}]))
    if drive:
        files = dict(store_path=str(d2_store), d1_store_dir=str(directory / 'd1'),
                     live_file=options['live_file'] or str(fleet_share / 'config/dev_live.json'),
                     intake_file=options['intake_file'],
                     intake_assignments_file=options['intake_assignments_file'],
                     intake_trajectories_file=options['c4_verified_trajectories_file'],
                     require_intake_surface=str(bool(options['gazebo_surface_evidence_dir']
                                                     and options['intake_assignments_file'])).lower(),
                     require_intake_post_contact=options['execute_post_contact'],
                     transporter_first_at_destination=options['transporter_first_at_destination'],
                     corridor_regions_file=options['regions_file'],
                     corridor_policy_file=options['grant_policy_file'])
        ready.append(launch_file('ax_fleet_manager', 'd2_live_dev.launch.py', robot_ids=ids,
                                 map_revision=map_revision, output_topic=TASK_TOPIC, **files,
                                 **{key: options[key] for key in ('a3_goal_inputs_file',
                                     'arm_retraction_profiles_file', 'sim_placement_file')}))
    else:
        ready.append(Node(package='ax_fleet_manager', executable='group_dev_publisher', output='screen',
                          parameters=[{'use_sim_time': True, 'store_path': str(d2_store),
                                       'output_topic': TASK_TOPIC}]))
        if options['intake_file']:
            from ax_fleet_manager.intake_node import load_intake_file

            _, intake_catalog = load_intake_file(options['intake_file'])
            if intake_catalog.map_revision != int(map_revision):
                raise ValueError('intake_file must use the launch map_revision')
            ready.append(Node(package='ax_fleet_manager', executable='d2_dev_intake', output='screen',
                              parameters=[{'use_sim_time': True, 'store_path': str(d2_store),
                                           'intake_file': options['intake_file']}]))
    record_configuration(run_records, options, map_yaml, initial_poses, diagnostic_models, eta_parameters,
                         control_records, report, capture)
    actions.append(OpaqueFunction(function=after_localization,
                                  args=[report, monotonic() + 125., ready]))
    return actions


def generate_launch_description():
    return LaunchDescription([*(DeclareLaunchArgument(key, default_value=value)
                                for key, value in OPTIONS.items()),
                              OpaqueFunction(function=configure)])
