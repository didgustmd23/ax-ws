"""Generate rev3 simulation reception, object matching and camera development profiles."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from generate_b3_regions import MAP_REVISION, ROOT, WORLD, build


EXAMPLE_OBJECT = 'sample_fit_medium_01'
NON_INTAKE_SAMPLE = 'sample_reject_wide_01'


def _boxes(world):
    models = {model.get('name'): model for model in ET.parse(world).iter('model')}
    result = {}
    for name in (EXAMPLE_OBJECT, NON_INTAKE_SAMPLE):
        model = models[name]
        if model.findtext('static', 'true').strip() != 'false' or len(model.findall('link')) != 1:
            raise ValueError(f'Expected the dynamic single-link Gazebo sample {name}')
        link = model.find('link')
        collision = link.findall('collision')
        if len(collision) != 1 or link.find('pose') is not None or collision[0].find('pose') is not None:
            raise ValueError(f'Unmodeled pose offset in the Gazebo sample {name}')
        size = [float(value) for value in collision[0].findtext('geometry/box/size').split()]
        mass = float(link.findtext('inertial/mass'))
        if len(size) != 3 or min(size) <= 0 or mass <= 0:
            raise ValueError(f'Invalid Gazebo sample geometry {name}')
        result[name] = size, mass
    return result


def _camera(robot, directory):
    width, height = 640, 480
    estimation = {
        'depth_min_m': .05, 'depth_max_m': 5., 'min_valid_points': 50, 'min_valid_fraction': .30,
        'inlier_distance_m': .005, 'ransac_iterations': 200, 'ransac_seed': 7,
        'min_inlier_fraction': .80, 'max_second_plane_fraction': .15,
        'min_component_fraction': .90, 'min_extent_m': .02, 'min_extent_ratio': .10,
        'extent_percentile': 0., 'axis_ambiguity_ratio': .05, 'max_incidence_deg': 75.,
    }
    return {f'/ax/{robot}/c2_surface': {'ros__parameters': {
        'use_sim_time': True, 'robot_id': robot, 'camera': 'arm_rgbd',
        'camera_frame': f'{robot}/arm_rgbd_optical_frame', 'detection_topic': 'perception/detections',
        'target_frame': 'map', 'time_source': 'sim', 'record_path': str(directory / f'{robot}-surface.jsonl'),
        'settings_source': 'rev3 Gazebo preview; C2 development estimator settings',
        'expected_width': width, 'expected_height': height, 'max_image_bytes': width * height * 4,
        'bundle_capacity': 8, 'part_capacity': 12, 'detection_capacity': 8, 'outcome_history': 32,
        'max_detections_per_array': 4, 'max_hypotheses_per_detection': 2, 'max_text_len': 256,
        'max_distortion_len': 8, 'diagnostic_rows_per_reason': 8, 'max_record_bytes': 64 * 1024 * 1024,
        'tf_pending_capacity': 8, 'max_age_s': .8, 'future_tolerance_s': .05,
        'assembly_wait_s': .6, 'detection_wait_s': .7, 'poll_period_s': .03,
        'state_period_s': 1., 'tf_wait_s': .5, 'tf_cache_s': 10.,
        'estimation': estimation, 'publish_surfaces': True,
    }}}


def generate(directory, robot):
    regions = build(WORLD)
    source = next(region for region in regions['regions'] if region['id'] == 'station_src')
    xmin, ymin, xmax, ymax = source['bounds']
    models = _boxes(WORLD)
    size, mass = models[EXAMPLE_OBJECT]
    tool = yaml.safe_load((ROOT / 'src/ax_description/config/epick.yaml').read_text(encoding='utf-8'))
    roof = tool['head_visual']
    cargo = yaml.safe_load((ROOT / 'src/ax_description/config/a1_validation.yaml').read_text(encoding='utf-8'))
    max_development_mass = max(cargo['mobility']['robot_2']['test_payloads_kg'])
    association_objects = {name: {'entity': name, 'class_id': 'box', 'size_xyz_m': dimensions}
                           for name, (dimensions, _) in models.items()}
    association_objects[EXAMPLE_OBJECT]['draft_planning'] = {
        'mass_kg': mass, 'suction_suitable': True, 'flatness_definition': 'plane_rms_m',
        'allow_axis_ambiguous': True,
        'constraints': {'version': 1, 'contact_width_m': roof['width_m'], 'contact_depth_m': roof['depth_m'],
                        'max_mass_kg': max_development_mass, 'min_confidence': .60},
    }
    common = {'simulation_only': True, 'world': 'ax_test', 'map_revision': MAP_REVISION}
    files = {
        'gazebo_receipt_profile': ('receipt.yaml', {**common,
            'zones': {'station_src': [[xmin, xmax], [ymin, ymax], [-.01, size[2] + .08]]},
            'destination_rules': {'station_src': 'station_dst'},
            'objects': {EXAMPLE_OBJECT: {'entity': EXAMPLE_OBJECT, 'object_class': 'box_small',
                                         'size_xyz_m': size}}}),
        'gazebo_association_boxes': ('association.yaml', {**common, 'objects': association_objects}),
        'c2_params_file': ('c2.yaml', _camera(robot, directory)),
    }
    directory.mkdir(parents=True)
    for parameter, (name, value) in files.items():
        path = directory / name
        path.write_text(yaml.safe_dump(value, allow_unicode=True, sort_keys=False), encoding='utf-8')
        print(f'{parameter}:={path}')
    print(f'c1_robot_id:={robot}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New directory for the development profiles')
    parser.add_argument('--robot', choices=('robot_1', 'robot_3'), default='robot_1')
    args = parser.parse_args()
    generate(args.output.resolve(), args.robot)


if __name__ == '__main__':
    main()
