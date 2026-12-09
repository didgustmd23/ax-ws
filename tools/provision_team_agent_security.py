"""Generate a development ROS security policy for the team Agent enclaves."""

import argparse
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


ROOT = '/ax/dev/team_sim/agent'
ENCLAVES = '/ax/team_sim'
PLANT_ENCLAVE = '/ax/gazebo_plant'
TASKS = '/ax/dev/team_sim/fleet_tasks'
ROBOTS = ('robot_1', 'robot_2', 'robot_3', 'robot_4')
MANIPULATORS = ('robot_1', 'robot_3')
PARAMETER_SERVICES = (
    'describe_parameters', 'get_parameters', 'get_parameter_types', 'list_parameters',
    'set_parameters', 'set_parameters_atomically', 'get_type_description',
)


def _permissions(profile, element, attribute, item, names):
    area = ET.SubElement(profile, element, {attribute: 'ALLOW'})
    for name in sorted(set(names)):
        ET.SubElement(area, item).text = name.lstrip('/')


def make_policy(robots, include_plant=False):
    policy = ET.Element('policy', version='0.2.0')
    enclaves = ET.SubElement(policy, 'enclaves')
    shared = [ROOT + '/receive_state', ROOT + '/decision']

    def add(identity, node, publishes, subscribes, *, requests=(), replies=()):
        enclave = ET.SubElement(enclaves, 'enclave', path=f'{ENCLAVES}/{identity}')
        profiles = ET.SubElement(enclave, 'profiles')
        profile = ET.SubElement(profiles, 'profile', ns='/', node=node)
        _permissions(profile, 'topics', 'publish', 'topic',
                     [*publishes, '/rosout', '/parameter_events'])
        _permissions(profile, 'topics', 'subscribe', 'topic',
                     [*subscribes, '/clock', '/parameter_events'])
        _permissions(profile, 'services', 'reply', 'service',
                     [*(f'/{node}/{service}' for service in PARAMETER_SERVICES), *replies])
        if requests:
            _permissions(profile, 'services', 'request', 'service', requests)

    plan = ROOT + '/agent_central/plan'
    reasoning = ROOT + '/agent_central/reasoning_state'
    snapshot = ROOT + '/snapshot'
    add('central', 'e1_central_planner', [plan, reasoning],
        [snapshot, *shared])
    scoped = [f'{ROOT}/{robot}/snapshot' for robot in robots]
    proposals = [f'{ROOT}/agent_{robot}/proposal' for robot in robots]
    observations = [TASKS, '/ax/dev/d2/inventory', '/ax/fleet/corridor/state']
    for robot in robots:
        prefix = f'/ax/{robot}'
        observations.extend(f'{prefix}/{suffix}' for suffix in
                            ('safety/state', 'safety/actuation_state', 'localization/health'))
        observations.append(f'{prefix}/manipulation/candidates' if robot in MANIPULATORS
                            else f'{prefix}/load/state')
    mode_service = ROOT + '/set_mode'
    budget_service = ROOT + '/query_budget'
    add('d4', 'd4_team_advisory', [snapshot, *shared, *scoped], [plan, reasoning, *proposals, *observations],
        replies=[mode_service, budget_service])
    add('operator', 'ax_gazebo_agent_operator', [], [], requests=[mode_service, budget_service])
    for robot, proposal in zip(robots, proposals):
        add(robot, f'e2_{robot}', [proposal], [f'{ROOT}/{robot}/snapshot', ROOT + '/receive_state'])
    if include_plant:
        enclave = ET.SubElement(enclaves, 'enclave', path=PLANT_ENCLAVE)
        profile = ET.SubElement(ET.SubElement(enclave, 'profiles'), 'profile',
                                ns='/', node='gazebo_plant')
        robot_topics = [f'/ax/{robot}/*' for robot in robots]
        dev_topics = [TASKS, '/ax/dev/d2/*', '/ax/fleet/corridor/*']
        shared_topics = ['/clock', '/tf', '/tf_static', '/map', '/map_updates', '/map_server/*',
                         '/diagnostics', '/rosout', '/parameter_events']
        _permissions(profile, 'topics', 'publish', 'topic', robot_topics + dev_topics + shared_topics)
        _permissions(profile, 'topics', 'subscribe', 'topic',
                     robot_topics + dev_topics + shared_topics + ['/ax/fleet/tasks'])
        services = robot_topics + ['/ax/dev/d2/*', '/ax/fleet/corridor/*', '/map_server/*',
                                  '/corridor_manager/*', '/d4_assignment_checks/*']
        for direction in ('request', 'reply'):
            _permissions(profile, 'services', direction, 'service', services)
        for direction in ('call', 'execute'):
            _permissions(profile, 'actions', direction, 'action', robot_topics)
    return policy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New private directory for generated files')
    parser.add_argument('--robots', nargs='+', default=list(ROBOTS), choices=ROBOTS)
    parser.add_argument('--plant-policy', type=Path,
                        help='Optional existing policy for the non-Agent simulation nodes')
    parser.add_argument('--gazebo-plant', action='store_true',
                        help='Include the shared development plant enclave for Gazebo')
    parser.add_argument('--sign', action='store_true', help='Create a fresh SROS2 keystore')
    args = parser.parse_args()
    if len(set(args.robots)) != len(args.robots):
        parser.error('Provide unique robot IDs')
    if args.gazebo_plant and args.plant_policy is not None:
        parser.error('Select the provided Gazebo plant profile or supply a plant policy')
    policy = make_policy(args.robots, args.gazebo_plant)
    other = args.plant_policy.resolve(strict=True) if args.plant_policy is not None else None
    if other is not None:
        plant = ET.parse(other).find('enclaves')
        if plant is None or any(enclave.get('path') == ENCLAVES
                                or (enclave.get('path') or '').startswith(ENCLAVES + '/')
                                for enclave in plant):
            parser.error('Plant policy must keep the reserved Agent enclave paths free')
    directory = args.output.expanduser().resolve()
    directory.mkdir(mode=0o700, parents=True)
    path = directory / 'agent-policy.xml'
    ET.indent(policy)
    with path.open('xb') as stream:
        ET.ElementTree(policy).write(stream, encoding='utf-8', xml_declaration=True)
    print(path)
    if args.sign:
        keystore = directory / 'keystore'
        policies = [str(path)] + ([str(other)] if other is not None else [])
        subprocess.run(['ros2', 'security', 'generate_artifacts', '-k', str(keystore),
                        '-p', *policies], check=True)
        print(keystore)


if __name__ == '__main__':
    main()
