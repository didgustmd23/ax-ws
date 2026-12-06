"""김성민의 기존 24개 시험을 파일별 독립 프로세스로 실행하고 근거를 보관합니다."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import xml.etree.ElementTree as ET

from kim_ros_test_domain import DEFAULT_DOMAIN_RANGE

ROOT = Path(__file__).resolve().parents[2]
# 앞 두 파일은 ROS 없이 7개, 뒤 다섯 파일은 격리 ROS 연결 17개다.
MODULES = (
    'test_a3_b3_launch_configuration', 'test_a3_runtime_authority_ledger',
    'test_c3_candidate_order_review', 'test_a3_runtime_authority_ros',
    'test_a3_d4_handoff_ros', 'test_a3_b3_team_launch', 'test_b3_b4_handoff_ros',
)


def main():
    """실패해도 다음 파일의 근거를 모으며 건너뛴 시험을 통과로 계산하지 않습니다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domains', default=DEFAULT_DOMAIN_RANGE)
    parser.add_argument('--output', type=Path, default=ROOT / 'docs/reports/kim_domains_20261207')
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, AX_KIM_TEST_DOMAINS=args.domains,
               AX_TEST_DOMAIN_LOG=str(out / 'domains.tsv'))
    results = []
    for name in MODULES:
        xml_path = out / (name + '.xml')
        # 중단된 재실행에서 예전 XML을 이번 결과처럼 읽지 않는다.
        xml_path.unlink(missing_ok=True)
        # 앞 시험의 ROS context·DDS 잔여 상태가 다음 시험에 섞이지 않게 프로세스를 나눈다.
        with (out / (name + '.log')).open('w') as log:
            process = subprocess.Popen(
                [sys.executable, '-m', 'pytest', 'tools/tests/' + name + '.py',
                 '-q', '--junitxml=' + str(xml_path)], cwd=ROOT, env=env,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                result = {'module': name, 'exit_code': process.wait(timeout=180)}
            except subprocess.TimeoutExpired:
                stop_group(process)
                result = {'module': name, 'exit_code': 124, 'timeout': True}
            except BaseException:
                stop_group(process)
                raise
        if xml_path.exists():
            suites = list(ET.parse(xml_path).getroot().iter('testsuite'))
            for key in ('tests', 'failures', 'errors', 'skipped'):
                result[key] = sum(int(s.get(key, 0)) for s in suites)
        results.append(result)
        (out / 'summary.json').write_text(json.dumps(results, ensure_ascii=False, indent=2))
        print(json.dumps(result), flush=True)
    return int(any(r['exit_code'] or r.get('skipped', 0) for r in results))


def stop_group(process):
    """중단 시 이번 실행기가 만든 그룹만 정리해 시험용 ROS 노드가 남지 않게 합니다."""
    for action, timeout in ((signal.SIGINT, 15), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, action)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            pass


if __name__ == '__main__':
    raise SystemExit(main())
