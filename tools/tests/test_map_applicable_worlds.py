"""채택 지도 ax_warehouse의 적용 월드 목록(applicable_worlds.yaml)이 실제 월드 파일·map_info와 맞는지 확인한다.

선택 가능한 월드는 현재 해시와 대조하고, 작성 월드는 채택 당시 커밋과 회차 해시로 확인한다.
적용 근거가 부족한 선택 가능 월드는 pending_worlds에 사유와 함께 둔다.
"""
import hashlib
from pathlib import Path
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[2]
MAP_DIR = ROOT / 'src/ax_localization/maps/ax_warehouse'
WORLDS = ROOT / 'src/ax_description/worlds'


# 파일의 sha256 16진 문자열을 돌려준다.
def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


# YAML 파일을 읽는다.
def load(name):
    return yaml.safe_load((MAP_DIR / name).read_text(encoding='utf-8'))


class MapApplicableWorlds(unittest.TestCase):

    def test_current_files_are_listed_once_by_name_and_hash(self):
        data = load('applicable_worlds.yaml')
        applied = data['applicable_worlds']
        pending = data.get('pending_worlds') or []
        current = [entry for entry in applied if not entry.get('source_commit')] + pending
        self.assertCountEqual([entry['launch_name'] for entry in current],
                              ['planned/ax_warehouse.world', 'planned/ax_warehouse_plain.world'])
        self.assertTrue({entry['sha256'] for entry in applied}.isdisjoint(entry['sha256'] for entry in pending))
        for entry in current:
            with self.subTest(world=entry['launch_name']):
                self.assertEqual(sha256(WORLDS / entry['launch_name']), entry['sha256'])
        for entry in pending:
            self.assertTrue(str(entry.get('reason') or '').strip(), entry['launch_name'])

    # 작성 월드는 map_info.yaml(생성 파일)의 월드 기록과 같은 바이트이고, revision도 같다
    def test_authored_world_matches_map_info(self):
        data = load('applicable_worlds.yaml')
        info = load('map_info.yaml')

        authored = data['authored_world']
        self.assertEqual(authored['launch_name'], info['world']['launch_name'])
        self.assertEqual(authored['sha256'], info['world']['world_sha256'])
        self.assertEqual(authored['sha256'], info['world']['world_copy']['sha256'])
        self.assertEqual(ROOT / authored['source'], WORLDS / info['world']['launch_name'])
        historical = [entry for entry in data['applicable_worlds'] if entry.get('source_commit')]
        self.assertEqual([(entry['launch_name'], entry['sha256'], entry['source_commit']) for entry in historical],
                         [(authored['launch_name'], authored['sha256'], info['code']['git_commit'])])
        self.assertEqual(data['map_revision'], info['map_revision'])


if __name__ == '__main__':
    unittest.main()
