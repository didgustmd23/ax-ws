#!/usr/bin/env python3
"""Simulated battery state from Gazebo model motion and charging pads."""

from collections import deque
from math import cos, hypot
from threading import Lock


RESERVE = 0.22
IDLE_POWER_RATIO = 0.15
ACTIVE_DRAIN_PER_SECOND = 1.0 / (18 * 3600)
CHARGE_PER_SECOND = 1.0 / (4 * 3600)
DOCK_RADIUS = 0.45
POSE_TTL_SECONDS = 0.5


class Battery:
    def __init__(self, stations):
        self.stations = stations
        self.remaining = 1.0
        self.previous = None
        self.docked_since = None
        self.charging = False
        self._readings = deque(maxlen=128)
        self._last_read_time = None

    def update(self, stamp, x, y, orientation):
        previous = self.previous
        self.previous = (stamp, x, y, orientation)
        if previous is None or not 0 < stamp - previous[0] <= POSE_TTL_SECONDS:
            if previous is not None and stamp < previous[0]:
                self._readings.clear()
            self.docked_since = None
            self.charging = False
        else:
            self._integrate(stamp, x, y, orientation, previous)
        self._readings.append((stamp, self.remaining, self.charging))

    def _integrate(self, stamp, x, y, orientation, previous):
        dt = stamp - previous[0]
        rotation_dot = abs(sum(a * b for a, b in zip(orientation, previous[3])))
        moving = (hypot(x - previous[1], y - previous[2]) > 0.02 * dt
                  or rotation_dot < cos(0.05 * dt / 2))
        on_pad = any(hypot(x - sx, y - sy) <= DOCK_RADIUS for sx, sy in self.stations)
        if moving or not on_pad:
            self.docked_since = None
        elif self.docked_since is None:
            self.docked_since = stamp
        self.charging = self.docked_since is not None and stamp - self.docked_since >= 1.0

        if self.charging:
            self.remaining = min(1.0, self.remaining + CHARGE_PER_SECOND * dt)
        else:
            drain = ACTIVE_DRAIN_PER_SECOND * (1.0 if moving else IDLE_POWER_RATIO)
            self.remaining = max(0.0, self.remaining - drain * dt)

    def reading_at(self, stamp):
        # Gazebo poses can arrive before the corresponding rate-limited ROS clock tick.
        if self._last_read_time is not None and stamp < self._last_read_time:
            self._readings.clear()
        self._last_read_time = stamp
        for reading in reversed(self._readings):
            age = stamp - reading[0]
            if age >= 0:
                return reading if age <= POSE_TTL_SECONDS else None
        return None


def main():
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GazeboNode
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import Bool

    class BatteryNode(Node):
        def __init__(self):
            super().__init__('sim_battery')
            robot = self.declare_parameter('robot_id', '').value
            world = self.declare_parameter('world_name', '').value
            locations = self.declare_parameter('station_xy', [0.0, 0.0]).value
            self.battery = Battery(list(zip(locations[::2], locations[1::2])))
            self.lock = Lock()
            self.publisher = self.create_publisher(BatteryState, 'battery_state', 10)
            self.low = self.create_publisher(Bool, 'battery_low', 10)
            pose_topic = self.declare_parameter('pose_topic', '').value
            self.topic = pose_topic or f'/world/{world}/dynamic_pose/info'
            self.transport = GazeboNode()

            def receive(message):
                for pose in message.pose:
                    if pose.name == robot:
                        stamp = (pose.header if pose_topic else message.header).stamp
                        stamp_s = (stamp.sec * 1_000_000_000 + stamp.nsec) / 1e9
                        q = pose.orientation
                        with self.lock:
                            self.battery.update(stamp_s, pose.position.x, pose.position.y,
                                                (q.x, q.y, q.z, q.w))
                        break

            if not self.transport.subscribe(Pose_V, self.topic, receive):
                raise RuntimeError(f'Cannot subscribe to {self.topic}')
            # Publish the cached state during sim pauses without integrating wall time.
            self.create_timer(0.2, self.publish_state, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def publish_state(self):
            now = self.get_clock().now()
            with self.lock:
                reading = self.battery.reading_at(now.nanoseconds / 1e9)
            if reading is None:
                return
            stamp, remaining, charging = reading

            msg = BatteryState()
            msg.header.stamp = Time(nanoseconds=round(stamp * 1e9), clock_type=now.clock_type).to_msg()
            msg.present = True
            msg.percentage = remaining
            for field in ('voltage', 'temperature', 'current', 'charge', 'capacity',
                          'design_capacity'):
                setattr(msg, field, float('nan'))
            msg.power_supply_status = msg.POWER_SUPPLY_STATUS_DISCHARGING
            if charging:
                msg.power_supply_status = (msg.POWER_SUPPLY_STATUS_FULL if remaining >= 1.0
                                           else msg.POWER_SUPPLY_STATUS_CHARGING)
            self.publisher.publish(msg)
            self.low.publish(Bool(data=remaining <= RESERVE))

    rclpy.init()
    node = None
    try:
        node = BatteryNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.transport.unsubscribe(node.topic)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
