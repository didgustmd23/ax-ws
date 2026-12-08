"""Check lane selection against the Gazebo B3 and D3 configuration."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / part) for part in (
    'src/ax_fleet_manager', 'src/ax_corridor_manager', 'src/ax_environment', 'tools',
)]

from ax_fleet_manager.corridor_routing import CorridorRouter  # noqa: E402
from ax_fleet_manager.inventory import parse_catalog  # noqa: E402
from ax_fleet_manager.ports import PortError  # noqa: E402
from generate_b3_regions import write_gazebo_bundle  # noqa: E402


@pytest.fixture
def router(tmp_path):
    regions, policy = write_gazebo_bundle(tmp_path, traffic_plan=True)
    node = SimpleNamespace(get_parameter=lambda _: SimpleNamespace(value=True))
    with patch('ax_fleet_manager.corridor_routing.Buffer'), patch(
        'ax_fleet_manager.corridor_routing.TransformListener',
    ):
        return CorridorRouter(node, regions, policy, '/ax/dev/d2_live/fleet_tasks', 3)


def test_select_lanes_from_travel_direction_or_emergency_destination(router):
    assert router.select(-2.0, 15.0, 'station_dst') == ('corridor_2', 'west')
    assert router.select(15.0, -2.0, 'station_src') == ('corridor_1', 'east')
    assert router.select(-2.0, 24.8, 'charging_station_destination') == ('corridor_3', 'west')
    assert router.select(15.0, -1.0, 'recovery_wait_src') == ('corridor_3', 'east')
    assert router.select(16.0, 24.8, 'charging_station_destination') is None
    with pytest.raises(PortError, match='D3_ROUTE_SIDE_UNAVAILABLE'):
        router.select(5.0, 15.0, 'station_dst')


def test_emergency_destinations_are_registered_in_the_development_catalog(router):
    fixture = ROOT / 'src/ax_fleet_manager/config/dev_live.json'
    catalog = parse_catalog(json.loads(fixture.read_text(encoding='utf-8'))['catalog'])
    zones = {item['id']: item['bounds'] for item in router.regions['regions']
             if item['kind'] in ('waiting', 'workstation')}
    for location_id in router.emergency_destinations:
        entry = catalog.get(location_id)
        assert entry['active'] and entry['zone_id'] == location_id
        if entry['purpose'] == 'WAIT':
            west, south, east, north = zones[location_id]
            for pose in entry['stop_poses'].values():
                assert west < pose['x'] < east and south < pose['y'] < north
    for location_id in ('station_src', 'station_dst'):
        station = catalog.get(location_id)
        other = catalog.get(location_id + '_b')
        west, south, east, north = zones[location_id]
        for role, pose in station['stop_poses'].items():
            assert west < pose['x'] < east and south < pose['y'] < north
            assert other['stop_poses'][role]['x'] - pose['x'] >= 2.5
            assert west < other['stop_poses'][role]['x'] < east
    assert catalog.get('station_src')['location_revision'] == 2
    assert catalog.get('station_dst_b')['location_revision'] == 2
    assert catalog.get('charging_station_source')['pose']['x'] == -8.2
    assert catalog.get('charging_station_destination')['pose']['x'] == 24.8
    for location_id in ('charging_station_source', 'charging_station_destination'):
        entry = catalog.get(location_id)
        assert entry['pose']['yaw'] == -math.pi / 2
        for pose in entry['stop_poses'].values():
            assert pose['x'] == entry['pose']['x'] and pose['y'] > entry['pose']['y']
            assert pose['yaw'] == -math.pi / 2
            # The complete Nav2 0.10 m goal tolerance stays inside the 0.45 m pad.
            assert math.dist((pose['x'], pose['y']), (entry['pose']['x'], entry['pose']['y'])) + .10 < .45
