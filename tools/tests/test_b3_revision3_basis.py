"""지도 번호만 바꾸지 않고 revision 3의 실제 월드 근거를 대조하는지 검사합니다."""

from copy import deepcopy
import hashlib
from pathlib import Path
import sys
from unittest.mock import patch

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
import generate_b3_regions as generator  # noqa: E402


def metadata():
    folder = ROOT / 'src/ax_localization/maps/ax_warehouse'
    return [yaml.safe_load((folder / name).read_text(encoding='utf-8'))
            for name in ('map_info.yaml', 'applicable_worlds.yaml')]


def test_current_map_rebases_development_catalog_without_approval():
    # 작성 당시 해시와 현재 적용 해시가 달라도 B2의 두 근거가 일치하면 개발 계산은 가능하다.
    catalog = generator.build()
    assert catalog['map_revision'] == metadata()[0]['map_revision'] == 3
    assert not catalog['approved']


def test_same_revision_with_other_world_hash_is_not_accepted():
    info, applicable = deepcopy(metadata())
    info['world']['world_sha256'] = '0' * 64
    with patch.object(generator.yaml, 'safe_load', side_effect=[info, applicable]):
        with pytest.raises(ValueError, match='월드 해시'):
            generator.build()


def test_historical_applicability_is_not_current_world_approval():
    info, applicable = deepcopy(metadata())
    applicable['applicable_worlds'] = [
        row for row in applicable['applicable_worlds'] if row.get('source_commit')]
    with patch.object(generator.yaml, 'safe_load', side_effect=[info, applicable]):
        with pytest.raises(ValueError, match='월드 해시'):
            generator.build()


@pytest.mark.parametrize('field,value', [
    ('sha256', '0' * 64), ('launch_name', 'planned/other.world'),
    ('source', 'src/ax_description/worlds/planned/other.world')])
def test_authored_world_identity_must_match_mapping_record(field, value):
    """현재 해시가 맞아도 지도 작성 근거의 다른 필드가 바뀌면 거절합니다."""
    info, applicable = deepcopy(metadata())
    applicable['authored_world'][field] = value
    with patch.object(generator.yaml, 'safe_load', side_effect=[info, applicable]):
        with pytest.raises(ValueError, match='월드 해시'):
            generator.build()


def test_mapping_commit_must_match_historical_entry():
    """다른 작성 커밋으로 바꾼 map_info를 현재 적용 등록만 보고 신뢰하지 않습니다."""
    info, applicable = deepcopy(metadata())
    info['code']['git_commit'] = '0' * 40
    with patch.object(generator.yaml, 'safe_load', side_effect=[info, applicable]):
        with pytest.raises(ValueError, match='월드 해시'):
            generator.build()


@pytest.mark.parametrize('mode', ['wrong_hash', 'duplicate', 'pending_only'])
def test_current_applicability_must_be_unique_and_exact(mode):
    """미등록·중복·적용 대기 항목을 B3가 현재 사용 근거로 바꾸지 않습니다."""
    info, applicable = deepcopy(metadata())
    current = next(row for row in applicable['applicable_worlds'] if not row.get('source_commit'))
    if mode == 'wrong_hash':
        current['sha256'] = '0' * 64
    elif mode == 'duplicate':
        applicable['applicable_worlds'].append(deepcopy(current))
    else:
        applicable['applicable_worlds'].remove(current)
        applicable['pending_worlds'].append(current)
    with patch.object(generator.yaml, 'safe_load', side_effect=[info, applicable]):
        with pytest.raises(ValueError, match='월드 해시'):
            generator.build()


def test_unregistered_world_bytes_are_rejected_even_through_build_argument(tmp_path):
    """별도 world 인자로 기준 파일 검사를 우회해 다른 형상을 생성하지 못하게 합니다."""
    changed = tmp_path / 'changed.world'
    changed.write_bytes(generator.WORLD.read_bytes() + b'\n<!-- unregistered change -->\n')
    with pytest.raises(ValueError, match='월드 해시'):
        generator.build(world=changed)


def test_pending_plain_world_cannot_be_used_for_catalog_generation():
    """단색 월드는 여전히 적용 대기다. 비슷한 형상이어도 운영 근거로 승격하지 않습니다."""
    pending = ROOT / 'src/ax_description/worlds/planned/ax_warehouse_plain.world'
    with pytest.raises(ValueError, match='월드 해시'):
        generator.build(world=pending)


def test_new_current_hash_does_not_rewrite_mapping_record():
    """새 적용 해시를 허용해도 B2 작성 기록이나 B3 승인 파일은 수정하지 않습니다."""
    info, applicable = metadata()
    current = next(row for row in applicable['applicable_worlds'] if not row.get('source_commit'))
    assert current['sha256'] == hashlib.sha256(generator.WORLD.read_bytes()).hexdigest()
    paths = [ROOT / 'src/ax_localization/maps/ax_warehouse/map_info.yaml',
             ROOT / 'src/ax_environment/config/ax_warehouse_regions.json']
    before = [path.read_bytes() for path in paths]
    generator.build()
    assert before == [path.read_bytes() for path in paths]
    assert info['world']['world_sha256'] == applicable['authored_world']['sha256']
