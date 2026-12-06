"""D2 원장 복원 때 작업 map_revision과 runtime 카탈로그 대조(#126) 단위 시험.

rev2 원장을 rev3 카탈로그로 열면 원장에 쓰기 전에 STORE_MAP_REVISION_MISMATCH로 시작을 거부한다.
같은 revision 원장은 기존대로 복원한다. ROS·Nav2는 쓰지 않는다(D1은 FakeLiveD1).
실행: python3 -m pytest -q -p no:launch_testing -p no:launch_ros \
      tools/tests/test_d2_restore_map_revision.py
"""
import sqlite3
import sys
from dataclasses import replace
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'ax_fleet_manager'))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from ax_fleet_manager import group_model as gm  # noqa: E402
from ax_fleet_manager.dev_fixtures import catalog_dict  # noqa: E402
from ax_fleet_manager.inventory import parse_catalog  # noqa: E402
from ax_fleet_manager.live_adapters import D1NavigationPort  # noqa: E402
from ax_fleet_manager.live_bridge import admit_fixture_once  # noqa: E402
from ax_fleet_manager.runtime import GroupRuntime  # noqa: E402
from ax_fleet_manager.task_store import TaskStore  # noqa: E402
import test_d2_live_bridge as lb  # noqa: E402

PLACES = {'station_src': 'STATION', 'station_dst': 'STATION'}
CAT2 = parse_catalog(catalog_dict(PLACES, map_revision=2))
CAT3 = parse_catalog(catalog_dict(PLACES, map_revision=3))


# 로봇별 가짜 D1 원장 클라이언트
def d1_clients(folder):
    return {r: lb.FakeLiveD1(str(folder / f'{r}.sqlite'), r) for r in lb.ROBOTS}


# 주어진 카탈로그 revision으로 runtime을 만든다(원장 복원 포함)
def make_runtime(folder, catalog, clients):
    nav = D1NavigationPort(clients, catalog, enabled=True)
    ports = {'LOCAL_TASK': lb.MockLocalTaskPort('t'), 'NAVIGATION': nav}

    return GroupRuntime(TaskStore(str(folder / 'd2.sqlite')), ports, lb.Clock(),
                        map_revision=catalog.map_revision, locations=catalog.revisions(),
                        mode=lb.MIXED, live_kinds=lb.LIVE_KINDS)


# 지정 지도 revision의 작업 사양
def spec(task_id, revision):
    return replace(lb.make_spec(task_id, 'box_a'), map_revision=revision)


# 작업 하나를 수용·시작한 원장을 만들고 닫는다
def write_ledger(folder, catalog):
    clients = d1_clients(folder)
    runtime = make_runtime(folder, catalog, clients)
    revision = catalog.map_revision
    admit_fixture_once(runtime, [spec('task_a', revision)],
                       {'task_a': lb.make_assignment('robot_1', 'robot_2')})
    assert runtime.registry.states['task_a'].task_state == gm.TASK_RUNNING

    runtime.store.close()
    for client in clients.values():
        client.close()


# 원장 파일의 작업 행·사건 수(쓰기 여부 확인용)
def ledger_snapshot(folder):
    with sqlite3.connect(str(folder / 'd2.sqlite')) as db:
        tasks = db.execute('SELECT task_id, revision, state_json FROM tasks').fetchall()
        tables = [r[0] for r in db.execute(
            "SELECT name FROM sqlite_master WHERE type='table' ORDER BY name")]
        counts = {t: db.execute(f'SELECT COUNT(*) FROM "{t}"').fetchone()[0] for t in tables}

    return tasks, counts


@pytest.fixture
def rev2_ledger(tmp_path):
    write_ledger(tmp_path, CAT2)
    return tmp_path


# 재현 1: rev2 원장을 rev3 카탈로그로 열면 시작을 거부하고 원장은 그대로 둔다
def test_rev2_ledger_rejected_under_rev3(rev2_ledger):
    before = ledger_snapshot(rev2_ledger)

    with pytest.raises(gm.SpecError) as error:
        make_runtime(rev2_ledger, CAT3, d1_clients(rev2_ledger))

    assert error.value.code == 'STORE_MAP_REVISION_MISMATCH'
    assert 'task_a' in str(error.value) and '2 != 3' in str(error.value)
    assert ledger_snapshot(rev2_ledger) == before


# 재현 2: 같은 task_id의 rev3 fixture 수용 전에 runtime 생성 단계에서 거부된다
# (이전에는 rev2 작업이 복원된 뒤 FIXTURE_TASK_MISMATCH로 실패했다)
def test_rev3_fixture_never_reaches_admission(rev2_ledger):
    with pytest.raises(gm.SpecError) as error:
        runtime = make_runtime(rev2_ledger, CAT3, d1_clients(rev2_ledger))
        admit_fixture_once(runtime, [spec('task_a', 3)],
                           {'task_a': lb.make_assignment('robot_1', 'robot_2')})

    assert error.value.code == 'STORE_MAP_REVISION_MISMATCH'


# 재현 3: 수용 경로의 rev2 작업은 기존대로 MAP_REVISION_MISMATCH다(전환 절차대로 새 원장 사용)
def test_new_rev2_task_rejected_on_new_rev3_ledger(tmp_path):
    runtime = make_runtime(tmp_path, CAT3, d1_clients(tmp_path))

    with pytest.raises(gm.SpecError) as error:
        runtime.admit(spec('task_b', 2))
    assert error.value.code == 'MAP_REVISION_MISMATCH'

    runtime.admit(spec('task_b', 3))
    assert runtime.registry.states['task_b'].spec.map_revision == 3
    runtime.store.close()


# 같은 revision 원장은 정상 복원한다(RESTORED_UNRECONCILED로 새 명령 차단)
def test_same_revision_ledger_restores(rev2_ledger):
    runtime = make_runtime(rev2_ledger, CAT2, d1_clients(rev2_ledger))
    state = runtime.registry.states['task_a']

    assert state.spec.map_revision == 2 and runtime.registry.map_revision == 2
    assert 'RESTORED_UNRECONCILED' in state.inhibit
    assert runtime.store.events('task_a')[-1][0] == 'Restore'
    runtime.store.close()


# rev3 원장도 rev2 카탈로그로는 열지 않는다(방향 무관)
def test_newer_ledger_rejected_under_older_catalog(tmp_path):
    write_ledger(tmp_path, CAT3)

    with pytest.raises(gm.SpecError) as error:
        make_runtime(tmp_path, CAT2, d1_clients(tmp_path))
    assert error.value.code == 'STORE_MAP_REVISION_MISMATCH'
