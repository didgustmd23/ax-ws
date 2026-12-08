"""Exercise normal D3 service handling with directional TF, B3 and D2 inputs."""
from hashlib import sha256
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest

from ax_interfaces.msg import ActuationState, CorridorObservation, CorridorObservationList
from ax_interfaces.msg import GroupTaskList, GroupTaskStatus
from ax_interfaces.srv import ReleaseCorridor, RequestCorridorEntry
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'tools/tests'), str(ROOT / 'src/ax_corridor_manager'), str(ROOT / 'src/ax_environment')]
from kim_ros_test_domain import setUpModule, tearDownModule  # noqa: E402, F401
from ax_corridor_manager.node import CorridorNode, STATE_QOS  # noqa: E402


class DirectionalServices(unittest.TestCase):
    def test_direction_emergency_and_release_through_ros_services(self):
        with tempfile.TemporaryDirectory() as directory:
            files = Path(directory)
            regions = json.loads((ROOT / 'src/ax_environment/config/ax_warehouse_regions.json').read_text())
            regions['approved'] = True
            region_file = files / 'regions.json'
            region_file.write_text(json.dumps(regions))
            policy = json.loads((ROOT / 'src/ax_corridor_manager/config/ax_warehouse_traffic.json').read_text())
            policy.update(schema_version=1, scope='operational', approved=True, map_revision=3,
                          regions_sha256=sha256(region_file.read_bytes()).hexdigest())
            policy_file = files / 'policy.json'
            policy_file.write_text(json.dumps(policy))
            rclpy.init(args=['--ros-args', '-p', f'regions_file:={region_file}', '-p', f'grant_policy_file:={policy_file}',
                             '-p', f'database:={files / "state.sqlite3"}'])
            manager = CorridorNode()
            peer = Node('d3_directional_test_peer')
            executor = SingleThreadedExecutor()
            executor.add_node(manager)
            executor.add_node(peer)
            try:
                self.exercise(manager, peer, executor)
            finally:
                executor.shutdown()
                peer.destroy_node()
                manager.destroy_node()
                rclpy.shutdown()

    def exercise(self, manager, peer, executor):
        approaches = {'robot_1': ('corridor_2', 13.0), 'robot_2': ('corridor_1', 0.5)}
        inside = set()
        destinations = {'robot_1': 'station_dst', 'robot_2': 'station_src'}
        transforms = TransformBroadcaster(peer)
        tasks = peer.create_publisher(GroupTaskList, '/ax/fleet/tasks', STATE_QOS)
        observation = {robot: peer.create_publisher(CorridorObservationList,
                       f'/ax/{robot}/perception/corridor_observation', STATE_QOS) for robot in approaches}
        stop = {robot: peer.create_publisher(ActuationState, f'/ax/{robot}/safety/actuation_state', STATE_QOS)
                for robot in approaches}
        entry_client = peer.create_client(RequestCorridorEntry, '/ax/fleet/corridor/request_entry')
        release_client = peer.create_client(ReleaseCorridor, '/ax/fleet/corridor/release')
        serial = 0

        def meta(message, stamp, source, version=1):
            message.meta.header.stamp = stamp
            message.meta.header.frame_id = 'map'
            message.meta.source_id = source
            message.meta.source_session_id = source
            message.meta.revision = serial
            message.meta.valid = True
            message.meta.schema_version = version

        def publish():
            nonlocal serial
            serial += 1
            stamp = peer.get_clock().now().to_msg()
            for robot, (lane, x) in approaches.items():
                frame = TransformStamped()
                frame.header.stamp, frame.header.frame_id = stamp, 'map'
                frame.child_frame_id = robot + '/base_link'
                frame.transform.translation.x = x
                frame.transform.rotation.w = 1.0
                transforms.sendTransform(frame)
                data = CorridorObservationList(robot_id=robot)
                meta(data, stamp, 'b3_corridor_observer')
                for corridor in manager.manager.corridor_ids:
                    item = CorridorObservation(corridor_id=corridor, robot_id=robot, position_valid=True)
                    item.observation = (item.INSIDE if robot in inside else item.APPROACHING) if lane == corridor else item.OUTSIDE
                    meta(item, stamp, 'b3_corridor_observer')
                    data.observations.append(item)
                observation[robot].publish(data)
                stopped = ActuationState(robot_id=robot, state=ActuationState.STOPPED)
                meta(stopped, stamp, 'a4_safety_gate', version=2)
                stop[robot].publish(stopped)

            assignments = GroupTaskList(tasks=[GroupTaskStatus(
                task_id=f'task-{robot}', state=GroupTaskStatus.RUNNING, assignment_generation=1,
                manipulator_robot_id=robot, destination_location_id=destination)
                for robot, destination in destinations.items()])
            meta(assignments, stamp, 'd2-traffic-test')
            tasks.publish(assignments)

        def wait(condition):
            deadline = time.monotonic() + 8
            next_publish = 0.0
            while time.monotonic() < deadline:
                if time.monotonic() >= next_publish:
                    publish()
                    next_publish = time.monotonic() + .05
                executor.spin_once(timeout_sec=.01)
                if condition():
                    return
            self.fail('Directional D3 test timed out awaiting ROS information')

        def request(lane, robot, identifier):
            future = entry_client.call_async(RequestCorridorEntry.Request(
                corridor_id=lane, robot_id=robot, request_id=identifier))
            wait(future.done)
            return future.result()

        def seen(robot, lane, side):
            state, _, actual = manager.manager._observation(robot, lane)
            return state == CorridorObservation.APPROACHING and actual == side

        def leave(lane, grant, next_lane):
            inside.add('robot_1')
            wait(lambda: next(row for row in manager.manager.snapshot()[1] if row['id'] == lane)['entered'])
            inside.remove('robot_1')
            approaches['robot_1'] = (next_lane, 0.5)
            wait(lambda: manager.manager._observation('robot_1', lane)[0] == CorridorObservation.OUTSIDE)
            pending = release_client.call_async(ReleaseCorridor.Request(
                corridor_id=lane, robot_id='robot_1', grant_id=grant, request_id=f'{lane}-exit'))
            wait(pending.done)
            self.assertTrue(pending.result().accepted)

        wait(lambda: entry_client.service_is_ready() and release_client.service_is_ready()
             and seen('robot_1', 'corridor_2', 'east') and seen('robot_2', 'corridor_1', 'west'))
        self.assertFalse(request('corridor_2', 'robot_1', 'wrong-central').granted)
        self.assertFalse(request('corridor_1', 'robot_2', 'wrong-right').granted)

        approaches['robot_1'] = ('corridor_2', .5)
        approaches['robot_2'] = ('corridor_1', 13.0)
        wait(lambda: seen('robot_1', 'corridor_2', 'west') and seen('robot_2', 'corridor_1', 'east'))
        center = request('corridor_2', 'robot_1', 'allowed-central')
        self.assertTrue(center.granted)
        self.assertTrue(request('corridor_1', 'robot_2', 'allowed-right').granted)

        leave('corridor_2', center.grant_id, 'corridor_3')
        wait(lambda: seen('robot_1', 'corridor_3', 'west'))
        self.assertFalse(request('corridor_3', 'robot_1', 'normal-on-emergency').granted)

        destinations['robot_1'] = 'charging_station_destination'
        wait(lambda: 'robot_1' in manager.manager.emergency_assignments)
        charge = request('corridor_3', 'robot_1', 'charging-on-emergency')
        self.assertTrue(charge.granted)
        leave('corridor_3', charge.grant_id, '')

        destinations['robot_1'] = 'station_dst'
        wait(lambda: 'robot_1' not in manager.manager.emergency_assignments)
        destinations['robot_1'] = 'recovery_wait_src'
        approaches['robot_1'] = ('corridor_3', 13.0)
        wait(lambda: 'robot_1' in manager.manager.emergency_assignments
             and seen('robot_1', 'corridor_3', 'east'))
        self.assertTrue(request('corridor_3', 'robot_1', 'recovery-on-emergency').granted)
