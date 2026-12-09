"""Start the team Gazebo launch with isolated ROS and Gazebo discovery."""

import argparse
from contextlib import contextmanager, ExitStack
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
from tempfile import gettempdir, mkdtemp
import time
from uuid import uuid4


REPOSITORY = Path(__file__).resolve().parents[1]


def _domain_is_in_use(domain):
    value = f'ROS_DOMAIN_ID={domain}'.encode()
    for process in Path('/proc').iterdir():
        if not process.name.isdecimal() or int(process.name) == os.getpid():
            continue
        try:
            if value in (process / 'environ').read_bytes().split(b'\0'):
                return True
        except OSError:
            continue
    return False


@contextmanager
def choose_domain():
    directory = Path(gettempdir()) / 'ax_team_domains'
    directory.mkdir(exist_ok=True)
    domains = list(range(141, 232))
    pivot = os.getpid() % len(domains)
    for domain in domains[pivot:] + domains[:pivot]:
        with (directory / f'{domain}.lock').open('ab') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                continue
            if _domain_is_in_use(domain):
                continue
            yield domain
            return
    raise RuntimeError('No isolated team ROS domain is available')


def finish(process):
    for sig, seconds in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=seconds)
        except subprocess.TimeoutExpired:
            continue
        break


def run(directory, launch_arguments):
    if any(':=' not in arg or not arg.split(':=', 1)[0] for arg in launch_arguments):
        raise ValueError('Launch arguments must use name:=value')
    overrides = dict(arg.split(':=', 1) for arg in launch_arguments)
    if 'state_dir' in overrides:
        raise ValueError('Use --state-dir on the session wrapper to retain logs and ledgers together')
    directory.mkdir(parents=True, exist_ok=True)
    logs = directory / 'sessions'
    logs.mkdir(exist_ok=True)
    session_dir = Path(mkdtemp(prefix='gazebo-', dir=logs))
    env = dict(os.environ)
    for name in ('ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS',
                 'ROS_SECURITY_KEYSTORE', 'ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY',
                 'ROS_SECURITY_ENCLAVE_OVERRIDE'):
        env.pop(name, None)
    profile = REPOSITORY / 'src/ax_description/config/fastdds_localhost_4robots.xml'
    with ExitStack() as scope:
        state_lock = scope.enter_context((directory / '.gazebo-team.lock').open('ab'))
        try:
            fcntl.flock(state_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f'The team ledgers are active in another session: {directory}') from exc
        domain = scope.enter_context(choose_domain())
        env.update(ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'ax_team_{uuid4().hex}',
                   ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                   FASTRTPS_DEFAULT_PROFILES_FILE=str(profile), ROS_HOME=str(session_dir / 'ros'))
        probe = subprocess.run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'],
                               cwd=REPOSITORY, env=env, capture_output=True, text=True, timeout=15)
        if probe.returncode or probe.stdout.strip():
            raise RuntimeError(f'ROS domain {domain} is unavailable for an isolated session')
        env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SYSTEM_DEFAULT'
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as socket_probe:
            socket_probe.bind(('127.0.0.1', 0))
            port = socket_probe.getsockname()[1]
        server_log = scope.enter_context((session_dir / 'discovery.log').open('w', encoding='utf-8'))
        discovery = subprocess.Popen(['fast-discovery-server', '-i', '0', '-l', '127.0.0.1',
                                      '-p', str(port)], env=env, stdout=server_log,
                                     stderr=subprocess.STDOUT, start_new_session=True)
        scope.callback(finish, discovery)
        time.sleep(.3)
        if discovery.poll() is not None:
            raise RuntimeError(f'Local DDS discovery server failed; see {server_log.name}')
        env['ROS_DISCOVERY_SERVER'] = f'127.0.0.1:{port}'
        cmd = ['ros2', 'launch', str(REPOSITORY / 'tools/team_simulation.launch.py'),
               f'state_dir:={directory}']
        if 'auto_gazebo_profiles' not in overrides:
            weights = overrides.get('c1_weights', 'auto')
            if weights == 'auto':
                weights = REPOSITORY / 'vision_models/box_w4_textured/weights/last.pt'
            default_profiles = str(bool(weights and weights != 'off' and Path(weights).is_file())).lower()
            cmd.append(f'auto_gazebo_profiles:={default_profiles}')
        cmd.extend(launch_arguments)
        manifest = {'domain': domain, 'gazebo_partition': env['GZ_PARTITION'],
                    'discovery': env['ROS_DISCOVERY_SERVER'], 'command': cmd}
        (session_dir / 'session.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2),
                                                 encoding='utf-8')
        print(f'Gazebo session {domain} | {session_dir}', flush=True)
        process = subprocess.Popen(cmd, cwd=REPOSITORY, env=env, start_new_session=True)
        scope.callback(finish, process)
        try:
            while True:
                try:
                    return process.wait(timeout=1.)
                except subprocess.TimeoutExpired:
                    if discovery.poll() is not None:
                        raise RuntimeError(f'Local DDS discovery server stopped; see {server_log.name}')
        except KeyboardInterrupt:
            return 130


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state-dir', type=Path, help='Directory for the ledgers and launch records')
    parser.add_argument('args', nargs='*', help='Arguments passed to the ROS launch')
    args = parser.parse_args()
    directory = args.state_dir.expanduser().resolve() if args.state_dir else Path(mkdtemp(prefix='ax-team-'))
    return run(directory, args.args)


if __name__ == '__main__':
    raise SystemExit(main())
