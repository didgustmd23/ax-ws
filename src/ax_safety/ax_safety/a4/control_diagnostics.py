#!/usr/bin/env python3
"""Report A4 control observations in a separate diagnostic process."""

import json
import math
from pathlib import Path
from time import monotonic

from ax_interfaces.msg import ActuationState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from ax_safety.a4.control_anomaly import validate_actuation_observation


FEATURES = ('linear_speed', 'angular_speed', 'max_joint_speed')
SCHEMA = 'a4-isolation-forest-v1'


class ControlDiagnostics(Node):
    def __init__(self):
        super().__init__('a4_control_diagnostics')
        self.robot_id = self.declare_parameter('robot_id', 'robot_1').value
        model_file = self.declare_parameter('model_file', '').value
        record_file = self.declare_parameter('record_file', '').value
        self.model = None
        if model_file:
            from ax_travel_time_ml.diagnostic_forest import DiagnosticForest

            self.model = DiagnosticForest(model_file, SCHEMA, FEATURES)
            if self.model.artifact.get('robot_id') != self.robot_id:
                raise ValueError('A4 diagnostic model belongs to another robot')
        self.record = Path(record_file).open('x', encoding='utf-8') if record_file else None
        self.last = None
        self.last_record_stamp = 0
        self.maximum_record_chars = 16 * 1024 * 1024
        self.written = 0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ActuationState, f'/ax/{self.robot_id}/safety/actuation_state', self.receive, qos)
        self.publisher = self.create_publisher(DiagnosticArray, f'/ax/{self.robot_id}/diagnostics/control', 10)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.5, self.publish_diagnostics, clock=self.steady)

    def receive(self, message):
        verdict = validate_actuation_observation(message, self.robot_id)
        meta = message.meta
        stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
        if (not verdict.valid or meta.source_id != 'a4_safety_gate'
                or not meta.source_session_id or stamp <= 0):
            self.last = None
            return
        now = self.get_clock().now().nanoseconds
        if stamp > now or now - stamp > 300_000_000:
            return
        if self.last is not None:
            previous_stamp, _, previous = self.last
            if (meta.source_session_id == previous.meta.source_session_id
                    and (meta.revision < previous.meta.revision or stamp <= previous_stamp)):
                return
            if meta.source_session_id != previous.meta.source_session_id:
                self.last_record_stamp = 0
        self.last = stamp, monotonic(), message

    def publish_diagnostics(self):
        now = self.get_clock().now()
        report = DiagnosticArray()
        report.header.stamp = now.to_msg()
        status = DiagnosticStatus(name=f'{self.robot_id}/A4 control diagnostic',
                                  hardware_id=self.robot_id, level=DiagnosticStatus.STALE)
        status.message = 'Missing or stale A4 input'
        report.status = [status]
        sample = self.last
        if sample is not None:
            stamp, received, message = sample
            if 0 <= now.nanoseconds - stamp <= 300_000_000 and monotonic() - received <= .3:
                inputs = tuple(getattr(message, name) for name in FEATURES)
                score = self.model.score(inputs) if self.model is not None else None
                status.level = DiagnosticStatus.OK
                status.message = 'Control measurement (diagnostics only)'
                status.values = [KeyValue(key=name, value=f'{value:.6f}')
                                 for name, value in zip(FEATURES, inputs)]
                if score is not None and math.isfinite(score):
                    status.values.append(KeyValue(key='isolation_score', value=f'{score:.6f}'))
                self.record_measurement(stamp, message, inputs)
        self.publisher.publish(report)

    def record_measurement(self, stamp, message, inputs):
        if self.record is None or stamp <= self.last_record_stamp:
            return
        row = {'robot_id': self.robot_id, 'stamp_ns': stamp, 'session': message.meta.source_session_id,
               'state': message.state, 'drive_allowed': message.drive_allowed, 'arm_allowed': message.arm_allowed,
               'valid': True, **dict(zip(FEATURES, inputs))}
        line = json.dumps(row, allow_nan=False, separators=(',', ':')) + '\n'
        if self.written + len(line) > self.maximum_record_chars:
            self.record.close()
            self.record = None
            return
        try:
            self.record.write(line)
            self.record.flush()
        except OSError as error:
            self.get_logger().warning(f'A4 diagnostic recording stopped: {error}')
            self.record.close()
            self.record = None
            return
        self.written += len(line)
        self.last_record_stamp = stamp

    def destroy_node(self):
        if self.record is not None:
            self.record.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = ControlDiagnostics()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
