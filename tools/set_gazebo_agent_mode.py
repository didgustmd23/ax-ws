"""Switch the development Agent layer between OFF and record-only ADVISORY."""

import argparse
import json
from pathlib import Path
from uuid import uuid4

from gazebo_session_environment import use_session


def request_mode(session_file, mode, reason, keystore):
    use_session(session_file, keystore=keystore, enclave='/ax/team_sim/operator' if keystore else None)

    import rclpy
    from ax_interfaces.msg import OperationMode
    from ax_interfaces.srv import SetOperationMode
    from rclpy.node import Node

    rclpy.init(args=[])
    node = Node('ax_gazebo_agent_operator', start_parameter_services=False)
    try:
        client = node.create_client(SetOperationMode, '/ax/dev/team_sim/agent/set_mode')
        if not client.wait_for_service(timeout_sec=5.):
            raise RuntimeError('Development D4 mode service is unavailable')
        call = SetOperationMode.Request(request_id='req-' + uuid4().hex, reason=reason,
                                        mode=OperationMode.OFF if mode == 'off' else OperationMode.ADVISORY)
        result = client.call_async(call)
        rclpy.spin_until_future_complete(node, result, timeout_sec=5.)
        if not result.done() or result.result() is None:
            raise RuntimeError('Development D4 mode response timed out')
        response = result.result()
        return {'accepted': response.accepted, 'reason_code': response.reason_code,
                'requested_mode': mode, 'request_id': call.request_id}
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session_file', type=Path)
    parser.add_argument('mode', choices=('off', 'advisory'))
    parser.add_argument('--keystore', type=Path)
    parser.add_argument('--reason', default='Gazebo development comparison')
    args = parser.parse_args()
    response = request_mode(args.session_file, args.mode, args.reason, args.keystore)
    print(json.dumps(response, ensure_ascii=False, indent=2))
    return 0 if response['accepted'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
