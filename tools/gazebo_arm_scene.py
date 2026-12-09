"""Extract box collision geometry from the warehouse SDF into an arm planning scene."""

import hashlib
import io
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def _numbers(text, count):
    values = [float(value) for value in text.split()]
    if len(values) != count or not all(math.isfinite(value) for value in values):
        raise ValueError(f'Expected {count} finite SDF values')
    return np.array(values)


def _local_pose(element, parent):
    pose = element.find('pose')
    if pose is None:
        return parent
    if pose.attrib:
        raise ValueError('Only parent-relative xyz/rpy poses are supported in the warehouse scene')
    x, y, z, roll, pitch, yaw = _numbers(pose.text or '', 6)
    position, rotation = parent
    return position + rotation.apply([x, y, z]), rotation * Rotation.from_euler('xyz', [roll, pitch, yaw])


def map_from_world(info):
    transform = info['T_world_map']['initial']
    rotation = Rotation.from_euler('z', transform['yaw_rad']).inv()
    origin = rotation.apply([-transform['x_m'], -transform['y_m'], 0.])
    return origin, rotation


def dynamic_model_names(world_file):
    world = ET.parse(world_file).getroot().find('world')
    if world is None or world.get('name') != 'ax_test':
        raise ValueError('Expected the ax_test warehouse world')
    return {model.get('name') for model in world.findall('model')
            if model.findtext('static', 'false').strip().lower() != 'true'}


def verified_warehouse(world_file, map_info_file):
    raw = Path(world_file).read_bytes()
    info_path = Path(map_info_file)
    info = yaml.safe_load(info_path.read_text(encoding='utf-8'))
    applicability = yaml.safe_load(info_path.with_name('applicable_worlds.yaml').read_text(encoding='utf-8'))
    launch_name = f'{Path(world_file).parent.name}/{Path(world_file).name}'
    digest = hashlib.sha256(raw).hexdigest()
    if (info['map_revision'] != 3 or applicability['map_revision'] != 3
            or not any(row.get('launch_name') == launch_name and row.get('sha256') == digest
                       and not row.get('source_commit') for row in applicability['applicable_worlds'])):
        raise ValueError('The SDF byte hash must be registered for the current rev3 map')
    return raw, info, digest


def warehouse_boxes(world_file, map_info_file, dynamic_models, contact_model=''):
    """Return map-frame boxes, except the explicitly named workpiece handled by the tool."""
    raw, info, digest = verified_warehouse(world_file, map_info_file)
    world = ET.parse(io.BytesIO(raw)).getroot().find('world')
    if (world is None or world.get('name') != 'ax_test' or info['map_revision'] != 3
            or world.findall('include') or world.findall('frame')):
        raise ValueError('Expected the rev3 warehouse with self-contained SDF collision geometry')
    root_frame = map_from_world(info)
    obstacles = {}
    dynamic_names = set()
    excluded = False
    seen_models = set()
    for model in world.findall('model'):
        name = model.get('name')
        if not name or name in seen_models or any(model.findall(tag) for tag in ('model', 'include', 'frame', 'joint')):
            raise ValueError('Expected unique flat warehouse models')
        seen_models.add(name)
        stationary = model.findtext('static', 'false').strip().lower() == 'true'
        if not stationary:
            dynamic_names.add(name)
        if name == contact_model:
            if stationary:
                raise ValueError('Only a dynamic workpiece can be left out of the obstacle list')
            excluded = True
            continue
        if stationary:
            model_pose = _local_pose(model, root_frame)
        else:
            actual = dynamic_models.get(name)
            if actual is None:
                raise ValueError(f'Dynamic warehouse object needs a current map pose: {name}')
            orientation = _numbers(' '.join(map(str, actual['orientation'])), 4)
            if not math.isclose(float(np.linalg.norm(orientation)), 1., abs_tol=1e-6):
                raise ValueError(f'Dynamic warehouse orientation must be unit length: {name}')
            model_pose = (_numbers(' '.join(map(str, actual['position'])), 3),
                          Rotation.from_quat(orientation))
        for link in model.findall('link'):
            frame = _local_pose(link, model_pose)
            for collision in link.findall('collision'):
                key = f'{name}/{link.get("name")}/{collision.get("name")}'
                geometry = collision.find('geometry')
                if key in obstacles or geometry is None or [item.tag for item in geometry] != ['box']:
                    raise ValueError(f'Unsupported or duplicate warehouse collision: {key}')
                dimensions = _numbers(geometry.findtext('box/size', ''), 3)
                if np.any(dimensions <= 0):
                    raise ValueError(f'Nonpositive collision size: {key}')
                position, rotation = _local_pose(collision, frame)
                obstacles[key] = {'position': position.tolist(), 'orientation': rotation.as_quat().tolist(),
                                  'size_xyz_m': dimensions.tolist()}
    if (contact_model and not excluded) or set(dynamic_models) - dynamic_names:
        raise ValueError('The configured dynamic model or workpiece is missing from the SDF')
    return obstacles, {'source': str(world_file), 'world_sha256': digest,
                       'map_revision': info['map_revision'], 'contact_model': contact_model}
