"""Apply the ROS/Gazebo transport settings saved by the team session wrapper."""

import json
import os
from pathlib import Path
import re


PROFILE = Path(__file__).resolve().parents[1] / 'src/ax_description/config/fastdds_localhost_4robots.xml'


def use_session(session_file, *, keystore=None, enclave=None):
    manifest = json.loads(Path(session_file).read_text(encoding='utf-8'))
    domain, endpoint, partition = (manifest[name] for name in ('domain', 'discovery', 'gazebo_partition'))
    match = re.fullmatch(r'127\.0\.0\.1:([1-9][0-9]{0,4})', endpoint) if isinstance(endpoint, str) else None
    if (type(domain) is not int or not 141 <= domain < 232 or not match or int(match[1]) > 65535
            or not isinstance(partition, str) or not re.fullmatch(r'ax_team_[0-9a-f]{32}', partition)):
        raise ValueError('Expected a locally isolated team Gazebo session manifest')
    if bool(keystore) != bool(enclave):
        raise ValueError('A secure session client needs both its keystore and enclave')
    for key in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROS_SECURITY_KEYSTORE',
                'ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_ENCLAVE_OVERRIDE'):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_DISCOVERY_SERVER=endpoint, GZ_PARTITION=partition,
                      ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(PROFILE))
    if keystore:
        resolved = Path(keystore).resolve(strict=True)
        if not re.fullmatch(r'(?:/[a-zA-Z][a-zA-Z0-9_]*)+', enclave):
            raise ValueError('Invalid enclave path')
        os.environ.update(ROS_SECURITY_KEYSTORE=str(resolved), ROS_SECURITY_ENABLE='true',
                          ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_ENCLAVE_OVERRIDE=enclave)
    return manifest
