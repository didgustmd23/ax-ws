"""D1 boundary checks: robot isolation, full shelf footprint and no gate bypass."""
import importlib.util
from pathlib import Path
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('navigation', ROOT/'src/ax_navigation/launch/navigation.launch.py')
navigation = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(navigation)


class NavigationConfig(unittest.TestCase):
    def test_role_footprints_and_sensor_isolation(self):
        mobility = yaml.safe_load((ROOT/'src/ax_description/config/a1_validation.yaml').read_text())['mobility']
        for robot in ('robot_1', 'robot_2', 'robot_3', 'robot_4'):
            namespace = '/ax/'+robot
            cfg = navigation.parameters(robot, mobility, '/fixture/navigate.xml')[namespace]
            for which in ('local_costmap', 'global_costmap'):
                costmap = cfg[which][which]['ros__parameters']
                self.assertEqual(costmap['robot_base_frame'], robot+'/base_link')
                expected = mobility['robot_1' if robot in ('robot_1','robot_3') else 'robot_2']['footprint_xy_m']
                self.assertEqual(yaml.safe_load(costmap['footprint']), expected)
                for source in ('front', 'rear'):
                    self.assertEqual(costmap['obstacle_layer'][source]['topic'],
                        namespace+'/sensors/'+source+'_lidar/scan_filtered')
            controller = cfg['controller_server']['ros__parameters']
            self.assertTrue(controller['enable_stamped_cmd_vel'])
            self.assertEqual(controller['odom_topic'], namespace+'/diff_drive_controller/odom')
            self.assertEqual(cfg['bt_navigator']['ros__parameters']['default_server_timeout'], 200)
            self.assertEqual(cfg['global_costmap']['global_costmap']['ros__parameters']['static_layer']['map_topic'], '/map')

    def test_invalid_robot_rejected(self):
        with self.assertRaises(ValueError):
            navigation.parameters('robot_5', {}, '')

    def test_no_recovery_motion_in_w2_tree(self):
        import xml.etree.ElementTree as ET
        tree = ET.parse(ROOT/'src/ax_navigation/config/navigate.xml')
        for name in ('Spin', 'BackUp', 'DriveOnHeading', 'RecoveryNode', 'ClearEntireCostmap'):
            self.assertFalse(tree.findall('.//'+name))

    def test_waiting_tree_uses_precise_stop_controller(self):
        import xml.etree.ElementTree as ET
        mobility = yaml.safe_load((ROOT/'src/ax_description/config/a1_validation.yaml').read_text())['mobility']
        config = navigation.parameters('robot_1', mobility, '/fixture/navigate.xml')['/ax/robot_1']
        controller = config['controller_server']['ros__parameters']
        planner = config['planner_server']['ros__parameters']
        tree = ET.parse(ROOT/'src/ax_navigation/config/navigate_wait.xml')
        action = tree.find('.//FollowPath')
        sequence = tree.find('.//BehaviorTree[@ID="MainTree"]/Sequence')
        goal = controller[sequence.find('SubTree').get('goal_checker')]
        follow = controller[action.get('controller_id')]
        self.assertLess(goal['xy_goal_tolerance'], controller['goal_checker']['xy_goal_tolerance'])
        self.assertLess(goal['yaw_goal_tolerance'], controller['goal_checker']['yaw_goal_tolerance'])
        self.assertLess(follow['rotate_to_heading_angular_vel'], controller['FollowPath']['rotate_to_heading_angular_vel'])
        self.assertLess(follow['min_approach_linear_velocity'], controller['FollowPath']['min_approach_linear_velocity'])
        self.assertTrue(follow['use_collision_detection'])
        planners = [action.get('planner_id') for action in tree.findall('.//Fallback/ComputePathToPose')]
        self.assertEqual(planners, ['GridBased', 'GridDijkstra'])
        self.assertIsNotNone(tree.find('.//Fallback/ReactiveSequence/IsPathValid'))
        self.assertIsNotNone(tree.find('.//Fallback/ReactiveSequence/Inverter/GlobalUpdatedGoal'))
        wait_planner = planner[planners[1]]
        self.assertTrue(planner['GridBased']['use_astar'])
        self.assertFalse(wait_planner['use_astar'])
        self.assertFalse(wait_planner['allow_unknown'])
        self.assertEqual(config['bt_navigator']['ros__parameters']['plugin_lib_names'], ['verify_waiting_pose'])
        self.assertEqual([child.tag for child in sequence], ['SubTree', 'VerifyWaitingPose', 'IfThenElse'])
        checks = sequence.findall('.//VerifyWaitingPose')
        self.assertEqual([check.get('allow_correction') for check in checks], ['true', 'false'])
        correction_branches = sequence.find('./IfThenElse/Sequence/Fallback')
        correction = correction_branches.find('SubTree')
        self.assertIn(correction.get('progress_checker'), controller['progress_checker_plugins'])
        self.assertIn(correction.get('goal_checker'), controller['goal_checker_plugins'])
        self.assertEqual(controller[correction.get('goal_checker')]['xy_goal_tolerance'], .055)
        destination = ET.parse(ROOT/'src/ax_navigation/config/navigate_wait_destination.xml')
        self.assertEqual(destination.find('include').get('path'), 'navigate_wait.xml')
        self.assertIsNotNone(destination.find('.//WaitingApproachPose'))
        final_goal = destination.findall('.//BehaviorTree/Sequence/SubTree')[1].get('goal_checker')
        self.assertLess(controller[final_goal]['xy_goal_tolerance'], goal['xy_goal_tolerance'])
        self.assertEqual(action.get('progress_checker_id'), '{progress_checker}')
        self.assertEqual(action.get('error_code_id'), '{follow_error}')
        self.assertEqual(correction_branches.find('ScriptCondition').get('code'), 'correction_error == 105')
        normal = ET.parse(ROOT/'src/ax_navigation/config/navigate.xml').find('.//FollowPath')
        self.assertEqual(normal.get('progress_checker_id'), 'progress_checker')
        normal_tree = ET.parse(ROOT/'src/ax_navigation/config/navigate.xml')
        self.assertEqual([node.get('planner_id') for node in normal_tree.findall('.//Fallback/ComputePathToPose')],
                         planners)


if __name__ == '__main__':
    unittest.main()
