"""김성민 담당 ROS 시험을 전용 범위에서 예약하고 실제 통신 충돌을 검사합니다."""
import os
import subprocess
import sys

import ros_test_domain

_state = None
# 2026-12-07 사용자 결정 권한에 따라 설정한 담당 시험 범위.
# 기존 고정 배정 60~69, 80~99, 101~140 및 Gazebo 141~231과 분리한다.
DEFAULT_DOMAIN_RANGE = '10-19'


def graph_names(domain, pattern, mode):
    """공용 탐색 코드를 사용하되 탐색 실패를 빈 그래프로 오인하지 않습니다."""
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    result = subprocess.run(
        [sys.executable, '-c', ros_test_domain.GRAPH_PROBE, pattern, '5.0', mode],
        env=env, capture_output=True, text=True, check=True, timeout=35)
    return sorted(set(result.stdout.split()))


def setUpModule():
    """잠금·실행 프로세스·ROS 그래프를 검사한 뒤에만 시험 환경을 적용합니다."""
    global _state
    # 미설정이면 기록된 담당 범위를 쓴다. 명시한 잘못된 값은 조용히 대체하지 않는다.
    configured = os.environ.get('AX_KIM_TEST_DOMAINS', DEFAULT_DOMAIN_RANGE)
    bounds = configured.split('-')
    if len(bounds) != 2:
        raise ValueError('AX_KIM_TEST_DOMAINS must be start-end')
    start, end = map(int, bounds)
    if not 1 <= start <= end < 100:
        raise ValueError('Kim test domains require a range within 1-99')
    if set(range(start, end + 1)) & (set(range(60, 70)) | set(range(80, 100))):
        raise ValueError('Kim test domains overlap another owner\'s fixed test range')
    domain, lock = ros_test_domain.reserve_domain(range(start, end + 1))
    # 잠금만으로 외부 노드까지 막을 수 없어 실제 그래프도 검사합니다.
    try:
        nodes = graph_names(domain, r'^/(?!ax_test_domain_probe$).+', 'nodes')
        services = graph_names(domain, r'^/ax/', 'services')
        if nodes or services:
            raise AssertionError(ros_test_domain.conflict_message(
                domain, nodes + services, '노드·서비스'))
    except BaseException:
        # 시작 실패 뒤 예약이 남아 다음 시험을 막지 않도록 잠금을 반환합니다.
        ros_test_domain.release(lock)
        raise
    previous = {key: os.environ.get(key) for key in (
        'ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')}
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    _state = {'domain': domain, 'lock': lock, 'previous': previous}


def tearDownModule():
    """성공·실패에 관계없이 이전 환경을 복원하고 예약을 반환합니다."""
    # 시험 전 환경을 복원하고 domain 예약을 해제합니다.
    global _state
    ros_test_domain.leave_module_domain(_state)
    _state = None
