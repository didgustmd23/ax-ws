"""Offline checks for E1 drafts and D1 wait geometry."""
import copy
import json
from pathlib import Path
import sys
from types import SimpleNamespace as Record
import unittest

from jsonschema import ValidationError
import yaml


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ax_e1'))
sys.path.insert(0, str(ROOT / 'src/ax_navigation/scripts'))
from planning import validate_draft
from waiting_location import waiting_goal


class WaitingLocationTest(unittest.TestCase):
    def setUp(self):
        self.regions = json.loads((ROOT / 'src/ax_environment/config/ax_warehouse_regions.json')
                                  .read_text(encoding='utf-8'))
        self.footprint = [(-.63, -.53), (.67, -.53), (.67, .53), (-.63, .53)]
        self.pose = Record(position=Record(x=-1.2, y=1.5, z=0.), orientation=Record(x=0., y=0., z=0., w=1.))
        stop = Record(robot_role='TRANSPORTER', pose=Record(header=Record(frame_id='map'), pose=self.pose),
                      position_tolerance_m=.1, yaw_tolerance_rad=.1)
        self.location = Record(location_id='wait_src', purpose='WAIT', state=1, AVAILABLE=1,
                               reservation_id='', location_revision=1, map_revision=3, stop_poses=[stop])

    def goal(self, map_revision=3):
        return waiting_goal(self.location, map_revision=map_revision, location_revision=1,
                            role='TRANSPORTER', regions=self.regions, footprint=self.footprint)

    def test_rev3_wait_requires_all_sources_to_match(self):
        self.assertEqual(self.regions['map_revision'], 3)
        self.regions['approved'] = True
        self.regions['map_revision'] = 2
        with self.assertRaisesRegex(ValueError, 'requested=3, location=3, regions=2'):
            self.goal(3)
        self.regions['map_revision'] = 3
        self.assertEqual(self.goal(3), (-1.2, 1.5, 0.))

    def test_map_catalog_requires_explicit_approval(self):
        with self.assertRaisesRegex(ValueError, 'Approved'):
            self.goal()
        self.regions['approved'] = True
        self.assertEqual(self.goal(), (-1.2, 1.5, 0.))

    def test_stale_reserved_edge_and_overlap(self):
        self.regions['approved'] = True
        self.location.location_revision = 2
        with self.assertRaises(ValueError):
            self.goal()
        self.location.location_revision = 1
        self.location.reservation_id = 'another-job'
        with self.assertRaises(ValueError):
            self.goal()
        self.location.reservation_id = ''
        self.pose.position.x = -0.3
        with self.assertRaisesRegex(ValueError, 'exceed'):
            self.goal()
        self.pose.position.x = -1.2
        self.regions['regions'].append(dict(id='other', kind='approach', bounds=[-2, 1, -1., 2]))
        with self.assertRaisesRegex(ValueError, 'overlaps'):
            self.goal()

    def test_destination_and_bad_role_pose(self):
        self.regions['approved'] = True
        self.location.location_id = 'wait_dst'
        self.pose.position.x, self.pose.position.y = 14.3, 3.5
        self.assertEqual(self.goal(), (14.3, 3.5, 0.))
        self.location.stop_poses[0].robot_role = 'MANIPULATOR'
        with self.assertRaisesRegex(ValueError, 'role-specific'):
            self.goal()

    def test_rev3_role_specific_wait_candidates_fit(self):
        mobility = yaml.safe_load((ROOT / 'src/ax_description/config/a1_validation.yaml')
                                  .read_text(encoding='utf-8'))['mobility']
        for zone, center, shifted, y in (
            ('wait_src', -1.05, -1.05, 1.5), ('wait_dst', 14.3, 14.275, 3.5)
        ):
            for role, robot, x in (
                ('TRANSPORTER', 'robot_2', center), ('MANIPULATOR', 'robot_1', shifted)
            ):
                with self.subTest(zone=zone, role=role):
                    self.location.location_id = zone
                    self.location.stop_poses[0].robot_role = role
                    self.pose.position.x, self.pose.position.y = x, y
                    args = dict(map_revision=3, location_revision=1, role=role,
                                footprint=mobility[robot]['footprint_xy_m'])
                    with self.assertRaisesRegex(ValueError, 'Approved'):
                        waiting_goal(self.location, regions=self.regions, **args)
                    self.assertEqual(waiting_goal(self.location,
                                                 regions=self.regions | {'approved': True}, **args),
                                     (x, y, 0.0))


class E1DraftTest(unittest.TestCase):
    def setUp(self):
        self.context = dict(snapshot_id=4, usable=True, team_id='team',
                            tasks={'job': {'object_id': 'box'}}, locations={'wait_src': 'WAIT'},
                            robot_roles={'robot_2': 'TRANSPORTER'}, predicates={'D': {'WAIT_FREE'}})
        step = dict(task_id='job', step_key='wait', depends_on=[], operation='WAIT',
                    robot_role='TRANSPORTER', robot_id='robot_2', object_id='box',
                    location_id='wait_src', preconditions=[dict(precondition_id='free', condition_owner='D',
                        robot_id='', predicate='WAIT_FREE')], on_failure='FAIL_TERMINATE', terminal=True)
        self.draft = dict(decision='PLAN', snapshot_id=4, explanation='Wait until dispatch',
                          team_id='team', task_ids=['job'], steps=[step])

    def test_plan_and_degraded_no_action(self):
        self.assertEqual(validate_draft(self.draft, self.context), self.draft)
        self.context['usable'] = False
        with self.assertRaises(ValueError):
            validate_draft(self.draft, self.context)
        validate_draft(dict(decision='NO_ACTION', snapshot_id=4, explanation='State unavailable'),
                       self.context)

    def test_reject_authority_coordinates_stale_and_cycles(self):
        for patch in ({'snapshot_id': 3}, {'sender_agent_id': 'central'}):
            with self.assertRaises((ValueError, ValidationError)):
                validate_draft(self.draft | patch, self.context)
        for patch in ({'x': 1}, {'operation': 'drive'}, {'depends_on': ['wait']}, {'robot_id': 'robot_1'}):
            draft = copy.deepcopy(self.draft)
            draft['steps'][0].update(patch)
            with self.assertRaises((ValueError, ValidationError)):
                validate_draft(draft, self.context)

    def test_policy_example_drafts_fit_schema(self):
        """Validate example response shapes. Policy decisions belong to the prompt."""
        self.context['locations'].update(bypass_exit='STATION', charger_fixture='STATION')
        template = self.draft['steps'][0] | dict(preconditions=[])
        wait = template
        bypass = template | dict(step_key='bypass', operation='NAVIGATE_TO', location_id='bypass_exit')
        charge = template | dict(step_key='charge', operation='NAVIGATE_TO', location_id='charger_fixture')
        unload = template | dict(step_key='unload', operation='UNLOAD_AND_PLACE',
                                 location_id='', terminal=False)
        for name, steps in (
            ('blocked_29s', [wait]),
            ('blocked_30s_with_bypass', [bypass]),
            ('bypass_status_unknown', [wait]),
            ('low_before_loading', [charge]),
            ('low_while_carrying', [unload, charge | dict(depends_on=['unload'])]),
        ):
            with self.subTest(name=name):
                draft = self.draft | dict(explanation=name, steps=steps)
                self.assertEqual(validate_draft(draft, self.context), draft)
        draft = dict(decision='NO_ACTION', snapshot_id=4, explanation='Cannot verify energy for bypass')
        self.assertEqual(validate_draft(draft, self.context), draft)
