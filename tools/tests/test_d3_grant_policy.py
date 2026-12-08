"""Test the D3 policy used by the normal node and its Gazebo-only area bundle."""
from hashlib import sha256
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / path) for path in ('src/ax_corridor_manager', 'src/ax_environment', 'tools')]
from ax_corridor_manager.manager import APPROACHING, BLOCKED_UNKNOWN, CorridorManager, OUTSIDE
from ax_corridor_manager.policy import approved_corridors, load_policy
from ax_corridor_manager.task_inputs import OPERATIONAL_TASK_TOPIC
from ax_environment.regions import parse_regions
from generate_b3_regions import write_gazebo_bundle, write_operational_review

DEV_TASKS = '/ax/dev/d2_live/fleet_tasks'


@pytest.fixture
def bundle(tmp_path):
    regions_file, policy = write_gazebo_bundle(tmp_path)
    regions_data = regions_file.read_bytes()
    return policy, regions_data, parse_regions(regions_data)


def test_bundle_limits_grants_to_central_corridor_and_preserves_other_observations(bundle):
    policy, regions_data, regions = bundle
    assert {item['id'] for item in regions['regions'] if item['kind'] == 'corridor'} == {
        'corridor_1', 'corridor_2', 'corridor_3'}
    assert approved_corridors('', regions_data, regions, use_sim_time=True, task_topic=DEV_TASKS) == ()
    assert approved_corridors(policy, regions_data, regions, use_sim_time=True,
                              task_topic=DEV_TASKS) == ('corridor_2',)


@pytest.mark.parametrize(('use_sim_time', 'task_topic'), [(False, DEV_TASKS), (True, OPERATIONAL_TASK_TOPIC)])
def test_gazebo_policy_rejects_wall_time_or_operational_topics(bundle, use_sim_time, task_topic):
    with pytest.raises(ValueError, match='Gazebo D3 policy'):
        approved_corridors(*bundle, use_sim_time=use_sim_time, task_topic=task_topic)


def test_gazebo_policy_cannot_be_used_with_changed_regions(bundle):
    policy, regions_data, regions = bundle
    with pytest.raises(ValueError, match='does not match'):
        approved_corridors(policy, regions_data + b'\n', regions, use_sim_time=True, task_topic=DEV_TASKS)


def test_operational_policy_rejects_a_gazebo_catalog(bundle):
    policy, _, _ = bundle
    record = json.loads(policy.read_text(encoding='utf-8'))
    record['scope'] = 'operational'
    policy.write_text(json.dumps(record), encoding='utf-8')
    with pytest.raises(ValueError, match='Operational D3 policy'):
        approved_corridors(*bundle, use_sim_time=True, task_topic=OPERATIONAL_TASK_TOPIC)


def test_both_approvals_required(bundle):
    policy, _, regions = bundle
    record = json.loads(policy.read_text(encoding='utf-8'))
    regions.update(approved=False)
    regions_data = json.dumps(regions).encode()
    record['regions_sha256'] = sha256(regions_data).hexdigest()
    policy.write_text(json.dumps(record), encoding='utf-8')
    assert approved_corridors(policy, regions_data, regions, use_sim_time=True, task_topic=DEV_TASKS) == ()


def test_approved_operational_record_matches_only_its_reviewed_corridor(bundle):
    policy, _, regions = bundle
    regions.pop('simulation_only')
    regions_data = json.dumps(regions).encode()
    record = json.loads(policy.read_text(encoding='utf-8'))
    record.update(scope='operational', regions_sha256=sha256(regions_data).hexdigest())
    policy.write_text(json.dumps(record), encoding='utf-8')
    assert approved_corridors(policy, regions_data, regions, use_sim_time=False,
                              task_topic=OPERATIONAL_TASK_TOPIC) == ('corridor_2',)
    with pytest.raises(ValueError, match='Operational D3 policy'):
        approved_corridors(policy, regions_data, regions, use_sim_time=False, task_topic=DEV_TASKS)


def test_unlisted_corridor_stays_blocked_and_listed_corridor_keeps_single_owner(bundle, tmp_path):
    corridors = approved_corridors(*bundle, use_sim_time=True, task_topic=DEV_TASKS)
    manager = CorridorManager(tmp_path / 'test.sqlite3', ['corridor_1', 'corridor_2', 'corridor_3'],
                              ['robot_1', 'robot_2'], enabled=True, grant_policy_approved=True,
                              grant_corridors=corridors)
    try:
        manager.assign(manager.robot_ids)
        for robot in manager.robot_ids:
            manager.observe(robot, {name: (OUTSIDE, True) for name in manager.corridor_ids})
            manager.stopped(robot, True)
        _, states = manager.snapshot()
        assert states[0]['state'] == BLOCKED_UNKNOWN
        assert manager.request('corridor_1', 'robot_1', 'out-of-scope')['reason_code'] == 'AUTHORITY_INVALID'
        entry = manager.request('corridor_2', 'robot_1', 'first')
        assert entry['granted']
        assert not manager.request('corridor_2', 'robot_2', 'second')['granted']
        assert not manager.release('corridor_2', 'robot_1', entry['grant_id'], 'early')['accepted']
    finally:
        manager.close()


def test_directional_bundle_and_draft_use_the_same_routes(tmp_path):
    region_file, policy_file = write_gazebo_bundle(tmp_path, traffic_plan=True)
    review = tmp_path / 'review.json'
    write_operational_review(review)
    assert json.loads(review.read_text())['approved'] is False
    region_data = region_file.read_bytes()
    corridors, rules, emergency_locations = load_policy(policy_file, region_data, parse_regions(region_data),
                                                       use_sim_time=True, task_topic=DEV_TASKS)
    assert set(corridors) == {'corridor_1', 'corridor_2', 'corridor_3'}
    assert rules == json.loads(review.read_text())['entry_rules'] == {
        'corridor_1': 'east', 'corridor_2': 'west', 'corridor_3': 'emergency'}
    assert emergency_locations == {'charging_station_source', 'charging_station_destination',
                                   'recovery_wait_src', 'recovery_wait_dst'}


@pytest.fixture
def directional_manager(tmp_path):
    rules = {'corridor_1': 'east', 'corridor_2': 'west', 'corridor_3': 'emergency'}
    now = [100.0]
    manager = CorridorManager(tmp_path / 'lanes.sqlite3', list(rules), ['robot_1', 'robot_2'], enabled=True,
                              grant_policy_approved=True, entry_rules=rules, clock=lambda: now[0])
    try:
        manager.assign(manager.robot_ids)
        for robot in manager.robot_ids:
            manager.stopped(robot, True)
            manager.observe(robot, {name: (OUTSIDE, True) for name in rules})
        yield manager, now
    finally:
        manager.close()


def approach(manager, corridor, robot, side):
    observations = {name: (APPROACHING if name == corridor else OUTSIDE, True)
                    for name in manager.corridor_ids}
    manager.observe(robot, observations, entry_sides={corridor: side})


@pytest.mark.parametrize(('corridor', 'allowed', 'wrong'), [
    ('corridor_1', 'east', 'west'), ('corridor_2', 'west', 'east')])
def test_one_way_entry_checks_pose_side_and_denies_two_owners(directional_manager, corridor, allowed, wrong):
    manager, _ = directional_manager
    for side, reason in ((None, 'CORRIDOR_BLOCKED'), (wrong, 'AUTHORITY_INVALID')):
        approach(manager, corridor, 'robot_2', side)
        decision = manager.request(corridor, 'robot_2', f'wrong-{side}')
        assert not decision['granted'] and decision['reason_code'] == reason
    approach(manager, corridor, 'robot_1', allowed)
    assert manager.request(corridor, 'robot_1', 'right-side')['granted']
    approach(manager, corridor, 'robot_2', allowed)
    assert not manager.request(corridor, 'robot_2', 'second-owner')['granted']
    approach(manager, corridor, 'robot_1', wrong)
    state = next(row for row in manager.snapshot()[1] if row['id'] == corridor)
    assert (state['state'], state['owner']) == (BLOCKED_UNKNOWN, 'robot_1')


def test_emergency_route_requires_fresh_explicit_dispatch(directional_manager):
    manager, now = directional_manager
    approach(manager, 'corridor_3', 'robot_1', 'west')
    assert not manager.request('corridor_3', 'robot_1', 'normal-assignment')['granted']
    manager.assign(manager.robot_ids, valid_for_s=.1, emergency_robots=['robot_1'])
    approach(manager, 'corridor_3', 'robot_1', None)
    waiting = manager.request('corridor_3', 'robot_1', 'missing-pose')
    assert not waiting['granted'] and waiting['reason_code'] == 'CORRIDOR_BLOCKED'
    approach(manager, 'corridor_3', 'robot_2', 'east')
    assert not manager.request('corridor_3', 'robot_2', 'other-robot')['granted']
    approach(manager, 'corridor_3', 'robot_1', 'west')
    grant = manager.request('corridor_3', 'robot_1', 'approved-emergency')
    assert grant['granted']
    now[0] += .2
    state = next(row for row in manager.snapshot()[1] if row['id'] == 'corridor_3')
    assert (state['state'], state['grant_id']) == (BLOCKED_UNKNOWN, grant['grant_id'])
