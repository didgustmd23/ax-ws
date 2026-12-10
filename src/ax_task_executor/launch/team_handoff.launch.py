"""김성민 담당 노드를 상대 파트의 공통 경로에 연결해 실행합니다."""
from pathlib import Path
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from ax_corridor_manager.task_inputs import checked_task_topic, OPERATIONAL_TASK_TOPIC
from ax_environment.regions import load_regions
from ax_task_executor.arm_retraction import load_retraction_profiles
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup_nodes(context):
    """로봇·모델 조합을 검증한 뒤 내 담당 노드만 구성합니다."""
    # B2와 같은 robot_ids 형식을 사용합니다. ID와 모델의 개수·순서가 맞아야 합니다.
    robot_ids = [value.strip() for value in
                 LaunchConfiguration('robot_ids').perform(context).split(',')]
    models = [value.strip() for value in
              LaunchConfiguration('robot_models').perform(context).split(',')]
    supported_robots = ('robot_1', 'robot_2', 'robot_3', 'robot_4')
    if (not robot_ids or len(robot_ids) != len(models)
            or len(set(robot_ids)) != len(robot_ids)
            or any(robot not in supported_robots for robot in robot_ids)
            or any(model not in ('AX_1', 'AX_2') for model in models)):
        raise ValueError('robot_ids must be unique robot_1~4 with one AX_1/AX_2 model per robot')
    regions = LaunchConfiguration('regions_file').perform(context)
    revision = int(LaunchConfiguration('map_revision').perform(context))
    if revision <= 0:
        raise ValueError('map_revision must be positive')
    region_path = regions or (Path(get_package_share_directory('ax_environment'))
                              / 'config' / 'ax_warehouse_regions.json')
    region_revision = load_regions(region_path)['map_revision']
    if region_revision != revision:
        raise ValueError(f'regions_file map_revision={region_revision} does not match launch map_revision={revision}')
    with_w3 = LaunchConfiguration('with_w3', default='false').perform(context).lower()
    if with_w3 not in ('true', 'false'):
        raise ValueError('with_w3 must be true or false')
    manipulation = LaunchConfiguration('enable_pick_and_place', default='false').perform(context)
    handoff_checks = LaunchConfiguration('enable_handoff_checks', default='false').perform(context)
    cargo_geometry = LaunchConfiguration('sim_cargo_geometry_file', default='').perform(context)
    complete_geometry = LaunchConfiguration('sim_complete_cargo_geometry', default='false').perform(context)
    arm_file = LaunchConfiguration('arm_retraction_profiles_file', default='').perform(context)
    profiles = load_retraction_profiles(arm_file, robot_ids) if arm_file else {}
    if any(robot in profiles and model != 'AX_1' for robot, model in zip(robot_ids, models)):
        raise ValueError('arm retraction profiles require AX_1 robots')
    if manipulation not in ('true', 'false'):
        raise ValueError('enable_pick_and_place must be true or false')
    task_topic = checked_task_topic(LaunchConfiguration(
        'fleet_tasks_topic', default=OPERATIONAL_TASK_TOPIC).perform(context))
    assignment_store = LaunchConfiguration('assignment_d2_store_path').perform(context)
    assignment_source = LaunchConfiguration('assignment_fleet_source').perform(context)
    with_c4 = LaunchConfiguration('with_c4').perform(context) == 'true'
    trajectories = LaunchConfiguration('c4_verified_trajectories_file').perform(context)
    reload_trajectories = LaunchConfiguration('reload_verified_trajectories').perform(context) == 'true'
    execute_post_contact = LaunchConfiguration('execute_post_contact').perform(context) == 'true'
    if reload_trajectories and not task_topic.startswith('/ax/dev/'):
        raise ValueError('Reloading trajectories requires a development task topic')
    if execute_post_contact and not (
            task_topic.startswith('/ax/dev/') and trajectories and with_c4):
        raise ValueError('Post-contact execution requires a development C4 trajectory catalog')
    surface_evidence = LaunchConfiguration('gazebo_surface_evidence_dir').perform(context)
    candidate_drafts = LaunchConfiguration('gazebo_candidate_drafts_dir').perform(context)
    ranking_model = LaunchConfiguration('c3_ranking_model_dir').perform(context)
    association_boxes = LaunchConfiguration('gazebo_association_boxes').perform(context)
    association_map_info = LaunchConfiguration('gazebo_association_map_info').perform(context)
    if (association_boxes or association_map_info) and not (
            association_boxes and association_map_info and surface_evidence):
        raise ValueError(
            'Gazebo association needs box geometry, map metadata and surface evidence')
    if candidate_drafts and not surface_evidence:
        raise ValueError('Gazebo geometry drafts need surface evidence')
    candidate_env = {}
    if surface_evidence:
        if not task_topic.startswith('/ax/dev/') or with_w3 != 'true':
            raise ValueError(
                'Prepared Gazebo surface evidence requires the development candidate nodes')
        adapter_path = Path(get_package_prefix('ax_perception')) / 'lib' / 'ax_perception'
        inherited = os.environ.get('PYTHONPATH', '')
        candidate_env['PYTHONPATH'] = os.pathsep.join(filter(None, (str(adapter_path), inherited)))
    timing_keys = ('retraction_duration_s', 'retraction_timeout_s',
                   'pick_and_place_timeout_s')
    arm_timing = {
        key: float(LaunchConfiguration(key).perform(context))
        for key in timing_keys if LaunchConfiguration(key).perform(context)
    }
    if bool(assignment_store) != bool(assignment_source):
        raise ValueError('assignment checks require both the D2 store path and exact source ID')
    remap = [(OPERATIONAL_TASK_TOPIC, task_topic)] if assignment_store else []
    with_d4 = LaunchConfiguration('with_d4', default='false').perform(context).lower()
    if with_d4 not in ('true', 'false'):
        raise ValueError('with_d4 must be true or false')
    if with_d4 == 'true' and task_topic != OPERATIONAL_TASK_TOPIC:
        raise ValueError(
            'with_d4=true requires the operational /ax/fleet/tasks topic; '
            'development /ax/dev topics cannot grant operational authority')
    nodes = []
    for robot, model in zip(robot_ids, models):
        # 기본은 로봇별 A3·B3다. 상대 파트 노드나 안전 허용 설정은 변경하지 않는다.
        common = {'robot_id': robot, 'use_sim_time': True}
        arm = profiles.get(robot)
        retraction = {}
        if arm is not None:
            retraction = {
                'enable_retract_arm': True,
                'retraction_pose_approved': True,
                'retraction_joint_names': list(arm.names),
                'retraction_joint_positions': list(map(float, arm.positions)),
                'retraction_position_tolerance_rad': float(arm.tolerance),
            }
        # 상대가 Gazebo 시각으로 보낸 stamp를 벽시계와 비교하지 않도록 내 노드의 시계를 맞춘다.
        nodes.extend([
            Node(package='ax_task_executor', executable='local_task_executor',
                 namespace=f'/ax/{robot}', name='local_task_executor', output='screen',
                 remappings=remap,
                 parameters=[dict(common, policy='operational',
                                  enable_handoff_checks=handoff_checks == 'true',
                                  enable_pick_and_place=manipulation == 'true' and model == 'AX_1',
                                  **(arm_timing if model == 'AX_1' else {}),
                                  **retraction)]),
            Node(package='ax_environment', executable='corridor_observer',
                 namespace=f'/ax/{robot}', name='corridor_observer', output='screen',
                 parameters=[dict(common, robot_model=model, regions_file=regions,
                                  map_revision=revision)]),
        ])
        if cargo_geometry and model == 'AX_2':
            nodes.append(Node(
                package='ax_task_executor', executable='sim_cargo_load',
                namespace=f'/ax/{robot}', name='sim_cargo_load', output='screen',
                remappings=remap,
                parameters=[dict(common, cargo_geometry_file=cargo_geometry,
                                 complete_cargo_geometry=complete_geometry == 'true',
                                 world_name=LaunchConfiguration(
                                     'sim_world_name').perform(context))]))
        if with_c4 and model == 'AX_1':
            nodes.append(Node(
                package='ax_c4', executable='manipulate_object_server',
                namespace=f'/ax/{robot}', name='manipulate_object_server', output='screen',
                remappings=remap, parameters=[dict(common, mock_execution=False,
                                                   reload_verified_trajectories=
                                                   reload_trajectories,
                                                   execute_post_contact=execute_post_contact,
                                                   verified_trajectories_file=trajectories)]))
        if with_w3 == 'true' and model == 'AX_1':
            # C3는 조작 역할 모델에만 시작한다. 실제 C2/C4 호출·검증기가 없으면 후보는 비어 있다.
            nodes.append(Node(
                package='ax_grasp_planner', executable='candidate_publisher',
                namespace=f'/ax/{robot}', name='candidate_publisher', output='screen',
                additional_env=candidate_env,
                parameters=[dict(common, gazebo_surface_evidence_dir=surface_evidence,
                                 gazebo_candidate_drafts_dir=candidate_drafts,
                                 ranking_model_dir=ranking_model,
                                 gazebo_association_boxes=association_boxes,
                                 gazebo_association_map_info=association_map_info)]))
    if with_d4 == 'true':
        nodes.append(Node(
            package='ax_d4', executable='d4_assignment_publisher',
            name='d4_assignment_publisher', output='screen',
            parameters=[{
                'tasks_topic': task_topic,
                'robot_ids': robot_ids,
                'use_sim_time': True,
            }]))
    if with_w3 == 'true':
        # D3는 전체 로봇을 받는 단일 원장이다.
        database = LaunchConfiguration('corridor_database', default='').perform(context)
        policy = LaunchConfiguration('grant_policy_file', default='').perform(context)
        parameters = {'use_sim_time': True, 'robot_ids': robot_ids, 'regions_file': regions,
                      'fleet_tasks_topic': task_topic}
        if policy:
            parameters['grant_policy_file'] = policy
        # B3와 D3는 같은 영역 파일을 읽는다. 관측 경계와 허가 대상이 서로 달라지지 않게 한다.
        if database:
            parameters['database'] = database
        nodes.append(Node(
            package='ax_corridor_manager', executable='corridor_manager',
            name='corridor_manager', output='screen', parameters=[parameters]))
    if assignment_store:
        nodes.append(Node(
            package='ax_d4', executable='d4_assignment_checks', output='screen',
            parameters=[{'robot_ids': robot_ids, 'use_sim_time': True,
                         'fleet_tasks_topic': task_topic, 'fleet_tasks_source': assignment_source,
                         'd2_store_path': assignment_store,
                         'allow_sim_development': task_topic != OPERATIONAL_TASK_TOPIC}]))
    return nodes


def generate_launch_description():
    """B2와 같은 로봇 목록 규칙에 선택적 C3/D3 실행 설정을 제공합니다."""
    return LaunchDescription([
        DeclareLaunchArgument('robot_ids', default_value='robot_1,robot_2'),
        DeclareLaunchArgument('robot_models', default_value='AX_1,AX_2'),
        DeclareLaunchArgument('regions_file', default_value=''),
        DeclareLaunchArgument('with_w3', default_value='false'),
        DeclareLaunchArgument('with_c4', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('c4_verified_trajectories_file', default_value=''),
        DeclareLaunchArgument(
            'reload_verified_trajectories', default_value='false',
            choices=['false', 'true']),
        DeclareLaunchArgument(
            'execute_post_contact', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('gazebo_surface_evidence_dir', default_value=''),
        DeclareLaunchArgument('gazebo_candidate_drafts_dir', default_value=''),
        DeclareLaunchArgument('c3_ranking_model_dir', default_value=''),
        DeclareLaunchArgument('gazebo_association_boxes', default_value=''),
        DeclareLaunchArgument('gazebo_association_map_info', default_value=''),
        DeclareLaunchArgument('assignment_d2_store_path', default_value=''),
        DeclareLaunchArgument('assignment_fleet_source', default_value=''),
        DeclareLaunchArgument('enable_pick_and_place', default_value='false',
                              choices=['false', 'true']),
        DeclareLaunchArgument('enable_handoff_checks', default_value='false',
                              choices=['false', 'true']),
        DeclareLaunchArgument('sim_cargo_geometry_file', default_value=''),
        DeclareLaunchArgument('sim_complete_cargo_geometry', default_value='false',
                              choices=['false', 'true']),
        DeclareLaunchArgument('sim_world_name', default_value='ax_test'),
        DeclareLaunchArgument('arm_retraction_profiles_file', default_value=''),
        DeclareLaunchArgument('with_d4', default_value='false'),
        DeclareLaunchArgument('retraction_duration_s', default_value=''),
        DeclareLaunchArgument('retraction_timeout_s', default_value=''),
        DeclareLaunchArgument('pick_and_place_timeout_s', default_value=''),
        DeclareLaunchArgument('corridor_database', default_value=''),
        DeclareLaunchArgument('grant_policy_file', default_value=''),
        DeclareLaunchArgument('fleet_tasks_topic', default_value=OPERATIONAL_TASK_TOPIC),
        # B2 채택 지도와 B3 영역의 번호를 맞춘다. 운영 영역 승인이나 배정을 대신 허용하지 않는다.
        DeclareLaunchArgument('map_revision', default_value='3'),
        OpaqueFunction(function=setup_nodes),
    ])
