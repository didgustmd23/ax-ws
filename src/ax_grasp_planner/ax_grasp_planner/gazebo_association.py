"""Match a C2 surface to one registered upright box in an isolated Gazebo world."""

from collections import deque
import math
from pathlib import Path
from threading import Lock
from time import monotonic

from ax_interfaces.msg import InventoryEntry, InventorySnapshot
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml


class GazeboAssociation:
    def __init__(self, node, boxes_file, map_info_file):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GazeboNode

        config = yaml.safe_load(Path(boxes_file).read_text(encoding='utf-8'))
        info = yaml.safe_load(Path(map_info_file).read_text(encoding='utf-8'))
        self.map_revision = info['map_revision']
        transform = info['T_world_map']['initial']
        self.tx, self.ty = transform['x_m'], transform['y_m']
        self.cos_yaw, self.sin_yaw = math.cos(transform['yaw_rad']), math.sin(transform['yaw_rad'])
        if (
            config.get('simulation_only') is not True
            or config['map_revision'] != self.map_revision
            or not all(math.isfinite(value) for value in (self.tx, self.ty))
            or config['world'] != 'ax_test'
        ):
            raise ValueError(
                'Gazebo association requires the matching simulation world and map revision'
            )
        self.boxes = config['objects']
        if not isinstance(self.boxes, dict) or not 1 <= len(self.boxes) <= 64:
            raise ValueError('Gazebo association needs up to 64 named box records')
        entities = set()
        for object_id, box in self.boxes.items():
            dimensions = box['size_xyz_m']
            if (
                not object_id
                or not isinstance(box['entity'], str)
                or not box['entity']
                or box['entity'] in entities
                or len(dimensions) != 3
                or not all(
                    type(value) in (int, float) and math.isfinite(value) and value > 0
                    for value in dimensions
                )
                or not isinstance(box['class_id'], str)
                or not box['class_id']
            ):
                raise ValueError(
                    'Each Gazebo box needs a unique model name, class and positive dimensions'
                )
            entities.add(box['entity'])

        self.node = node
        self.entities = entities
        self.inventory = None
        self.samples = deque(maxlen=64)
        self.lock = Lock()
        node.create_subscription(
            InventorySnapshot,
            '/ax/dev/d2/inventory',
            self.receive_inventory,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.transport = GazeboNode()
        self.topic = '/world/ax_test/dynamic_pose/info'
        if not self.transport.subscribe(Pose_V, self.topic, self.receive_poses):
            raise RuntimeError('Could not subscribe to Gazebo box poses')

    def close(self):
        self.transport.unsubscribe(self.topic)

    def receive_inventory(self, message):
        self.inventory = (message, monotonic())

    def receive_poses(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nsec
        poses = {}
        for pose in message.pose:
            if pose.name not in self.entities:
                continue
            p, q = pose.position, pose.orientation
            poses[pose.name] = None if pose.name in poses else (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        with self.lock:
            if self.samples and stamp < self.samples[-1][0]:
                self.samples.clear()
            self.samples.append((stamp, monotonic(), poses))

    def match(self, message):
        if (
            not message.meta.valid
            or message.status != 'VALID'
            or message.validity_scope != 'plane_fit'
            or message.normal_convention != 'camera_facing'
            or message.transform_status != message.TRANSFORM_OK
            or message.transform_stamp_ns != message.stamp_ns
            or len(message.transformed) != 1
        ):
            return None
        surface = message.transformed[0]
        center = (surface.center.x, surface.center.y, surface.center.z)
        normal = (surface.normal.x, surface.normal.y, surface.normal.z)
        if (
            surface.frame_id != 'map'
            or not all(math.isfinite(value) for value in (*center, *normal))
            or not math.isclose(math.hypot(*normal), 1.0, abs_tol=0.01)
            or normal[2] < 0.98
            or not all(
                math.isfinite(value) and value > 0 for value in (surface.width_m, surface.depth_m)
            )
            or not math.isfinite(message.score)
            or not 0 <= message.score <= 1
        ):
            return None
        inventory = self.inventory
        if inventory is None or monotonic() - inventory[1] >= 2.0:
            return None
        snapshot = inventory[0]
        meta = snapshot.meta
        now_ns = self.node.get_clock().now().nanoseconds
        stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
        if (
            not meta.valid
            or meta.schema_version != 1
            or meta.revision <= 0
            or meta.source_id != 'd2_dev_intake'
            or not meta.source_session_id
            or snapshot.map_revision != self.map_revision
            or stamp <= 0
            or not 0 <= now_ns - stamp < 2_000_000_000
        ):
            return None
        with self.lock:
            recent = [
                sample
                for sample in self.samples
                if 0 <= monotonic() - sample[1] < 0.5
                and 0 < sample[0] <= now_ns
                and abs(message.stamp_ns - sample[0]) <= 50_000_000
            ]
        if not recent:
            return None
        _, _, poses = min(recent, key=lambda sample: abs(sample[0] - message.stamp_ns))
        matches = []
        for object_id, box in self.boxes.items():
            if box['class_id'] != message.class_id:
                continue
            pose = poses.get(box['entity'])
            if pose is None:
                return None
            x, y, z, qx, qy, qz, qw = pose
            if not all(math.isfinite(value) for value in pose) or not math.isclose(
                math.hypot(qx, qy, qz, qw), 1.0, abs_tol=0.01
            ):
                return None
            if 1 - 2 * (qx * qx + qy * qy) < 0.998:
                return None
            dx, dy = x - self.tx, y - self.ty
            map_x = self.cos_yaw * dx + self.sin_yaw * dy
            map_y = -self.sin_yaw * dx + self.cos_yaw * dy
            length, width, height = box['size_xyz_m']
            actual_sides = sorted((length, width))
            observed_sides = sorted((surface.width_m, surface.depth_m))
            if (
                math.hypot(center[0] - map_x, center[1] - map_y) <= min(length, width) * 0.25
                and abs(center[2] - z - height / 2.0) <= 0.02
                and all(
                    actual * 0.2 <= observed <= actual + 0.02
                    for observed, actual in zip(observed_sides, actual_sides)
                )
            ):
                matches.append(object_id)
        if len(matches) != 1:
            return None
        object_id = matches[0]
        items = [item for item in snapshot.items if item.object_id == object_id]
        if (
            len(items) != 1
            or items[0].state != InventoryEntry.AT_SOURCE
            or items[0].isolated
            or not items[0].location_id
            or items[0].revision <= 0
        ):
            return None
        return {
            'observation_id': message.observation_id,
            'robot_id': message.robot_id,
            'object_id': object_id,
            'observation_stamp_ns': message.stamp_ns,
            'observation_frame_id': message.meta.header.frame_id,
            'judged_by': 'c3_gazebo_association',
            'method': 'registered_upright_box_top_center',
            'evidence_ref': f'gazebo:{self.boxes[object_id]["entity"]}:{message.stamp_ns}',
            'result': 'MATCH',
        }

    def draft_inputs(self, message):
        association = self.match(message)
        if association is None:
            return None
        box = self.boxes[association['object_id']]
        planning = box.get('draft_planning')
        if (
            not isinstance(planning, dict)
            or {
                'mass_kg',
                'suction_suitable',
                'flatness_definition',
                'allow_axis_ambiguous',
                'constraints',
            }
            - planning.keys()
        ):
            return None
        revision = self.inventory[0].meta.revision
        return {
            'simulation_only': True,
            'source_id': message.meta.source_id,
            'source_session_id': message.meta.source_session_id,
            'revision': message.meta.revision,
            'association': association,
            'frame': 'transformed',
            'path_frame_id': 'map',
            'constraints': planning['constraints'],
            'metadata': {
                'object_id': {
                    'value': association['object_id'],
                    'source': association['evidence_ref'],
                },
                'scene_revision': {'value': revision, 'source': 'd2_dev_intake'},
                'accepted_frames': {'value': ['map'], 'source': 'gazebo_draft_profile'},
                **{
                    key: {'value': planning[key], 'source': 'gazebo_draft_profile'}
                    for key in (
                        'mass_kg',
                        'suction_suitable',
                        'flatness_definition',
                        'allow_axis_ambiguous',
                    )
                },
            },
        }
