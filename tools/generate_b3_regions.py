#!/usr/bin/env python3
"""두 창고 월드(planned/ax_warehouse.world)의 SDF 형상에서 B3 영역 파일을 만든다(개발용, 미승인).

사용: python3 tools/generate_b3_regions.py [--check]
- 출력: src/ax_environment/config/ax_warehouse_regions.json. --check는 쓰지 않고 현재 파일과 같은지만 확인한다(다르면 종료 코드 1).
- --gazebo-output 경로는 별도 폴더에 중앙 통로 B3 영역과 대응하는 D3 정책을 만든다.
- 통로: corridor_<n>_wall_north·south의 안쪽 면(y)과 문 벽(wall_*_door_section)의 바깥 면(x) 사이.
- 접근 구역: 각 통로 양 입구 바깥에 통로 폭과 같은 폭, 깊이 APPROACH_DEPTH_M(개발값)으로 둔다.
- 작업대: source_pickup_zone·destination_unload_zone 모델의 바닥 표시 상자.
- 대기 지점: 개발용 제안 사각형. 접근 구역·통로·작업대·충돌 형상과 떨어져 있어야 한다(시험에서 확인).
- world→map: 채택 지도 revision 3의 검증용 초기값 (−6.8, 0, 0). 운영 정합 승인은 별도다.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / 'src/ax_description/worlds/planned/ax_warehouse.world'
OUTPUT = ROOT / 'src/ax_environment/config/ax_warehouse_regions.json'
MAP_README = 'src/ax_localization/maps/ax_warehouse/README.md'
TRAFFIC_RULES = ROOT / 'src/ax_corridor_manager/config/ax_warehouse_traffic.json'

# revision 3의 초기 변환은 같지만 최적 정합과 약 5.7cm 차이가 있어 실제 TF 검증은 별도다.
# 번호만 자동 추종하거나 최적 정합값/지도 이미지 원점을 영역 좌표로 대신 사용하지 않는다.
T_WORLD_MAP = (-6.8, 0.0, 0.0)
MAP_REVISION = 3


def check_map_basis(world=None):
    """지도 작성 기록과 현재 적용 월드를 각각 확인하고 미등록 월드는 거절합니다."""
    directory = ROOT / 'src/ax_localization/maps/ax_warehouse'
    info = yaml.safe_load((directory / 'map_info.yaml').read_text(encoding='utf-8'))
    applicable = yaml.safe_load((directory / 'applicable_worlds.yaml').read_text(encoding='utf-8'))
    if info['map_revision'] != MAP_REVISION or applicable['map_revision'] != MAP_REVISION:
        raise ValueError('B2 채택 지도 revision 변경: B3 영역 근거를 재검증하세요.')
    # map_info는 지도를 만든 당시의 기록이다. 현재 파일의 주석까지 같아야 하는 것은 아니다.
    # 대신 B2가 선언한 작성 해시·커밋과 현재 적용 해시를 따로 연결해야 한다.
    name = 'planned/ax_warehouse.world'
    authored = applicable.get('authored_world') or {}
    authored_digest = info['world']['world_sha256']
    authored_commit = info.get('code', {}).get('git_commit')
    authored_ok = (
        info['world'].get('launch_name') == name
        and authored.get('launch_name') == name
        and authored.get('source') == 'src/ax_description/worlds/' + name
        and authored.get('sha256') == authored_digest
        and bool(authored_commit)
        and any(row.get('source_commit') == authored_commit
                and row.get('sha256') == authored_digest and row.get('launch_name') == name
                for row in applicable['applicable_worlds']))
    digest = hashlib.sha256(Path(world or WORLD).read_bytes()).hexdigest()
    current = [row for row in applicable['applicable_worlds']
               if row.get('launch_name') == name and not row.get('source_commit')]
    # pending_worlds나 과거 커밋 항목은 현재 적용 승인이 아니다. 정확히 한 현재 항목만 허용한다.
    if not authored_ok or len(current) != 1 or current[0].get('sha256') != digest:
        raise ValueError('B2 채택 월드 해시 변경: B3 영역 근거를 재검증하세요.')
    initial = info['T_world_map']['initial']
    if not all(math.isclose(value, initial[key], rel_tol=0, abs_tol=1e-6)
               for value, key in zip(T_WORLD_MAP, ('x_m', 'y_m', 'yaw_rad'))):
        raise ValueError('B2 초기 좌표 변환 변경: B3 경계를 재검증하세요.')


# 접근 구역 깊이(개발값): AX_1 이동 자세 외곽 길이 1.60 m(a1_validation.yaml footprint)와 비슷하게 잡아
# 입구 바로 앞에서 통로를 향한 로봇 한 대가 들어가는 깊이로 둔다. 운영 합의값이 아니다.
APPROACH_DEPTH_M = 1.5

# 대기 지점(개발 제안, world 좌표 [xmin, ymin, xmax, ymax]). 접근 구역에서 0.8 m 이상, 랙·작업대에서 떨어진 빈 바닥.
WAITING_WORLD = {
    'wait_src': [-9.0, 0.5, -6.7, 2.5],
    'wait_dst': [6.5, 2.5, 8.5, 4.5],
}

GAZEBO_RECOVERY_WORLD = {
    'recovery_wait_src': [-8.85, 2.65, -6.75, 4.65],
    'recovery_wait_dst': [9.15, 4.1, 11.25, 6.1],
}

# 작업대 ID와 월드 바닥 표시 모델
STATIONS = {'station_src': 'source_pickup_zone', 'station_dst': 'destination_unload_zone'}


# SDF 모델의 (x, y) 위치와 상자 크기(x, y)를 읽는다. 회전이 있는 모델은 지원하지 않는다.
def model_boxes(world=WORLD):
    root = ET.parse(world).getroot()
    boxes = {}

    for model in root.iter('model'):
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        size = model.find('.//geometry/box/size')

        if size is None:
            continue

        if any(abs(v) > 1e-9 for v in pose[3:6]):
            raise ValueError(f'회전한 모델은 지원하지 않음: {model.get("name")}')

        sx, sy, _ = [float(v) for v in size.text.split()]
        has_collision = model.find('.//collision') is not None
        boxes[model.get('name')] = {'x': pose[0], 'y': pose[1], 'sx': sx, 'sy': sy, 'collision': has_collision}

    return boxes


# 상자 하나의 축 정렬 경계 [xmin, ymin, xmax, ymax]
def box_bounds(box):
    return [box['x'] - box['sx'] / 2, box['y'] - box['sy'] / 2, box['x'] + box['sx'] / 2, box['y'] + box['sy'] / 2]


# world 경계를 map 경계로 옮긴다(yaw 0 평행 이동만).
def world_to_map(bounds):
    if abs(T_WORLD_MAP[2]) > 1e-12:
        raise ValueError('회전한 T_world_map은 지원하지 않음')

    ox, oy = T_WORLD_MAP[0], T_WORLD_MAP[1]
    return [bounds[0] - ox, bounds[1] - oy, bounds[2] - ox, bounds[3] - oy]


# 소수 6자리 반올림(파일 비교를 안정적으로 하기 위함)
def rounded(values):
    return [round(v + 0.0, 6) for v in values]


# 통로 n의 world 경계: 남·북 벽 안쪽 면과 서·동 문 벽 바깥 면
def corridor_world(boxes, number):
    north = box_bounds(boxes[f'corridor_{number}_wall_north'])
    south = box_bounds(boxes[f'corridor_{number}_wall_south'])
    west = box_bounds(boxes['wall_source_door_section_1'])
    east = box_bounds(boxes['wall_destination_door_section_1'])
    return [west[0], south[3], east[2], north[1]]


# 영역 하나를 world·map 경계와 함께 만든다.
def region(region_id, kind, world_bounds, basis, **extra):
    item = {'id': region_id, 'kind': kind, 'bounds': rounded(world_to_map(world_bounds)),
            'world_bounds': rounded(world_bounds), 'basis': basis}
    item.update(extra)
    return item


# 전체 영역 파일 내용을 만든다.
def build(world=None):
    # 지도 번호만 올려 통과시키지 않고, 기존 경계의 기준 변환도 현재 B2 근거와 대조한다.
    world = Path(world or WORLD)
    check_map_basis(world)
    boxes = model_boxes(world)
    regions = []

    # 1) 통로 3개
    corridors = {}
    for number in (1, 2, 3):
        bounds = corridor_world(boxes, number)
        corridors[number] = bounds
        regions.append(region(
            f'corridor_{number}', 'corridor', bounds,
            f'SDF corridor_{number}_wall_north/south 안쪽 면(y)과 wall_source/destination_door_section 바깥 면(x) 사이'))

    # 2) 각 통로 양 입구의 접근 구역(서쪽 입구는 +X, 동쪽 입구는 −X로 진입)
    for number, (x0, y0, x1, y1) in corridors.items():
        regions.append(region(
            f'corridor_{number}_approach_west', 'approach', [x0 - APPROACH_DEPTH_M, y0, x0, y1],
            f'corridor_{number} 서쪽 입구 바깥, 통로 폭, 깊이 {APPROACH_DEPTH_M} m(개발값: AX_1 이동 외곽 길이 수준)',
            corridor_id=f'corridor_{number}', entry_heading_rad=0.0))
        regions.append(region(
            f'corridor_{number}_approach_east', 'approach', [x1, y0, x1 + APPROACH_DEPTH_M, y1],
            f'corridor_{number} 동쪽 입구 바깥, 통로 폭, 깊이 {APPROACH_DEPTH_M} m(개발값: AX_1 이동 외곽 길이 수준)',
            corridor_id=f'corridor_{number}', entry_heading_rad=round(math.pi, 6)))

    # 3) 작업대(월드 바닥 표시 구역)
    for station_id, model in STATIONS.items():
        regions.append(region(station_id, 'workstation', box_bounds(boxes[model]),
                              f'SDF {model} 바닥 표시 상자(충돌 없음). 접근 조건·용량은 D2 확인 전'))

    # 4) 대기 지점(개발 제안)
    for waiting_id, bounds in WAITING_WORLD.items():
        regions.append(region(waiting_id, 'waiting', bounds,
                              'B3 개발 제안 빈 바닥. 접근 구역·통로·작업대·충돌 형상과 떨어짐(시험 확인). 안전 주차 승인 아님'))

    return {
        'schema_version': 1,
        'world': 'planned/ax_warehouse.world',
        'world_variants': ['planned/ax_warehouse.world', 'planned/ax_warehouse_plain.world'],
        'frame_id': 'map',
        'map_revision': MAP_REVISION,
        'approved': False,
        'reason': 'DEVELOPMENT_ONLY; B3 개발용 좌표. 통로·접근·대기 경계와 로봇 외곽 팀 합의(B3/D1/D3/A4/D2) 전',
        'source': 'tools/generate_b3_regions.py',
        'transform': {
            'T_world_map': list(T_WORLD_MAP),
            'rule': 'map = world − (T_world_map.x, T_world_map.y), yaw 0',
            'basis': f'{MAP_README} 채택 지도 revision {MAP_REVISION}의 검증용 T_world_map 초기값 '
                     '(map 원점 = robot_2 출발 자세). 최적 정합값·이미지 원점은 사용하지 않으며 운영 승인은 별도',
        },
        'approach_depth_m': APPROACH_DEPTH_M,
        'regions': regions,
    }


def write_gazebo_bundle(directory, *, traffic_plan=False):
    """중앙 통로와 대기 지점 검증에 사용할 Gazebo 영역·정책을 저장한다."""
    directory.mkdir(parents=True, exist_ok=True)
    catalog = build()
    catalog.update(approved=True, simulation_only=True,
                   reason='GAZEBO_INTEGRATION; 창고 rev3 중앙 통로와 대기 지점')
    if traffic_plan:
        catalog['reason'] = 'GAZEBO_INTEGRATION; 창고 rev3 통로별 진입과 복구 대기'
        catalog['regions'].extend(
            region(name, 'waiting', bounds, 'Gazebo 복구 정차 검증용. 창고 rev3 지도 빈 바닥.')
            for name, bounds in GAZEBO_RECOVERY_WORLD.items()
        )
    regions = directory / 'gazebo_regions.json'
    regions_data = (json.dumps(catalog, indent=2, ensure_ascii=False) + '\n').encode('utf-8')
    regions.write_bytes(regions_data)
    policy = directory / 'gazebo_grant_policy.json'
    record = dict(schema_version=1, scope='gazebo', policy='single_owner_fifo_v1', approved=True, corridors=['corridor_2'],
                  map_revision=catalog['map_revision'], regions_sha256=hashlib.sha256(regions_data).hexdigest())
    if traffic_plan:
        record.update(json.loads(TRAFFIC_RULES.read_text(encoding='utf-8')))
    policy.write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')
    return regions, policy


def write_operational_review(path):
    content = OUTPUT.read_bytes()
    approved_regions = json.loads(content)
    if approved_regions['map_revision'] != MAP_REVISION:
        raise ValueError('D3 정책은 채택 B3 영역의 현재 지도 revision이 필요합니다.')
    record = dict(schema_version=1, scope='operational', approved=False, map_revision=MAP_REVISION,
                  regions_sha256=hashlib.sha256(content).hexdigest())
    record.update(json.loads(TRAFFIC_RULES.read_text(encoding='utf-8')))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='현재 파일과 같은지만 확인')
    mode.add_argument('--gazebo-output', type=Path, help='Gazebo 중앙 통로 영역과 정책을 저장할 폴더')
    mode.add_argument('--operational-policy-review', type=Path, help='운영 통행 정책 검토본 저장 경로')
    parser.add_argument('--traffic-plan', action='store_true', help='Gazebo에 일방통행과 비상 통로 정책 적용')
    arguments = parser.parse_args()

    if arguments.traffic_plan and not arguments.gazebo_output:
        parser.error('--traffic-plan은 --gazebo-output과 함께 사용합니다.')

    if arguments.gazebo_output:
        for path in write_gazebo_bundle(arguments.gazebo_output, traffic_plan=arguments.traffic_plan):
            print(f'작성: {path}')
        return

    if arguments.operational_policy_review:
        write_operational_review(arguments.operational_policy_review)
        print(f'작성: {arguments.operational_policy_review}')
        return

    text = json.dumps(build(), indent=2, ensure_ascii=False) + '\n'

    if arguments.check:
        same = OUTPUT.is_file() and OUTPUT.read_text(encoding='utf-8') == text
        print('같음' if same else f'다름: {OUTPUT}')
        sys.exit(0 if same else 1)

    OUTPUT.write_text(text, encoding='utf-8')
    print(f'작성: {OUTPUT}')


if __name__ == '__main__':
    main()
