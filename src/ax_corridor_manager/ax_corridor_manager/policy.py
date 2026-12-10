"""Check whether the supplied D3 policy authorizes the selected B3 regions."""

from hashlib import sha256
import json
from pathlib import Path

from ax_corridor_manager.task_inputs import OPERATIONAL_TASK_TOPIC

POLICY = 'single_owner_fifo_v1'
DIRECTIONAL_POLICY = 'directional_fifo_v1'


def load_policy(path, regions_data, regions, *, use_sim_time, task_topic):
    """Activate a reviewed policy only for its exact catalog and deployment scope."""
    if not path:
        return (), {}, frozenset()

    record = json.loads(Path(path).read_text(encoding='utf-8'))
    if (
        not isinstance(record, dict)
        or type(record.get('schema_version')) is not int
        or record['schema_version'] != 1
        or record.get('policy') not in (POLICY, DIRECTIONAL_POLICY)
        or type(record.get('approved')) is not bool
    ):
        raise ValueError('Invalid D3 grant policy record')

    region_hash = sha256(regions_data).hexdigest()
    if (
        type(record.get('map_revision')) is not int
        or record['map_revision'] != regions['map_revision']
        or record.get('regions_sha256') != region_hash
    ):
        raise ValueError('D3 grant policy does not match the B3 region file and map revision')

    scope = record.get('scope')
    if scope == 'gazebo':
        if (
            not use_sim_time
            or task_topic == OPERATIONAL_TASK_TOPIC
            or regions.get('simulation_only') is not True
        ):
            raise ValueError(
                'Gazebo D3 policy requires sim time, a development task topic '
                'and simulation-only B3 regions'
            )
    elif scope == 'operational':
        if task_topic != OPERATIONAL_TASK_TOPIC or regions.get('simulation_only', False):
            raise ValueError(
                'Operational D3 policy requires the fleet task topic and operational B3 regions'
            )
    else:
        raise ValueError('D3 grant policy scope must be gazebo or operational')

    corridors = record.get('corridors')
    known = {item['id'] for item in regions['regions'] if item['kind'] == 'corridor'}
    if (
        not isinstance(corridors, list)
        or not corridors
        or any(not isinstance(value, str) or value not in known for value in corridors)
        or len(set(corridors)) != len(corridors)
    ):
        raise ValueError('D3 policy must list distinct corridors in the B3 region file')

    rules = {}
    emergency_destinations = frozenset()
    if record['policy'] == DIRECTIONAL_POLICY:
        rules = record.get('entry_rules')
        if (
            not isinstance(rules, dict)
            or set(rules) != set(corridors)
            or any(rule not in ('west', 'east', 'emergency') for rule in rules.values())
        ):
            raise ValueError(
                'D3 directional policy needs one west, east or emergency rule per corridor'
            )
        destinations = record.get('emergency_destinations')
        if not isinstance(destinations, dict) or set(destinations) != {'charging', 'recovery'}:
            raise ValueError('D3 emergency policy needs charging and recovery destination IDs')
        if any(
            not isinstance(values, list)
            or not values
            or any(not isinstance(value, str) or not value.strip() for value in values)
            for values in destinations.values()
        ):
            raise ValueError('D3 emergency destinations must be nonempty location ID lists')
        all_destinations = destinations['charging'] + destinations['recovery']
        emergency_destinations = frozenset(all_destinations)
        if len(emergency_destinations) != len(all_destinations):
            raise ValueError('D3 emergency destination IDs must be distinct')

    if not record['approved'] or not regions['approved']:
        return (), {}, frozenset()
    return tuple(corridors), rules, emergency_destinations


def approved_corridors(path, regions_data, regions, *, use_sim_time, task_topic):
    return load_policy(
        path, regions_data, regions, use_sim_time=use_sim_time, task_topic=task_topic
    )[0]
