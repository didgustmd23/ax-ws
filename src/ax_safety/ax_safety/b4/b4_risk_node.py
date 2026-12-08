#!/usr/bin/env python3
"""실제 ROS2 입력 -> B4 위험 판단 -> 계약 SafetyState 10Hz.

센서 Topic은 임의로 가정하지 않는다: scan_topic / front_range_topic /
rear_range_topic은 A1/B1 토픽 확인 후 파라미터로 입력한다.
미연결·오래됨·손상됨은 UNKNOWN + 완전 차단한다.
"""
import math
import time
import uuid

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import BatteryState, LaserScan, Range
from ax_interfaces.msg import SafetyState, LocalizationHealth, CorridorObservationList
from ax_safety.b4.risk_rules import RiskInputs, assess_risk, UNKNOWN
from ax_safety.b4.battery_rules import assess_battery


# ROS Time 메시지를 초 단위 실수로 바꿔 센서 timestamp 신선도를 계산한다.
def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def boottime_seconds():
    """계약의 수신 경과시간 기준인 CLOCK_BOOTTIME을 반환한다.

    센서 stamp는 ROS sim time으로 검사하지만, 수신 공백은 호스트의
    절전·시간 조정·시뮬레이션 일시정지에 영향을 받지 않는 boot time으로
    측정한다. 기준값을 완화하지 않고 계약의 두 시간 기준을 분리한다.
    """
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def minimum_sector(scan, target, half_width):
    """레이저 부채꼴에서 가장 가까운 유효 거리. inf는 측정 최대거리로 취급."""
    distances = []
    for idx, raw in enumerate(scan.ranges):
        angle = scan.angle_min + idx * scan.angle_increment
        difference = math.atan2(math.sin(angle - target), math.cos(angle - target))
        if abs(difference) > half_width:
            continue
        if math.isnan(raw) or raw < 0:
            continue
        if math.isinf(raw):
            if raw > 0 and scan.range_max > 0:
                distances.append(float(scan.range_max))
        elif scan.range_min <= raw <= scan.range_max:
            distances.append(float(raw))
    return min(distances) if distances else None




# B4 센서·위치·통로 관측을 받아 10 Hz SafetyState를 발행하는 ROS 노드이다.
# 실제 센서 토픽 이름은 launch/config에서 주입하고, A4는 이 노드의 결과를 최종 게이트 입력으로 사용한다.
class B4RiskNode(Node):
    """한 로봇의 센서 입력을 B4 위험 판단과 SafetyState로 연결한다.

    배터리 상태는 상대 토픽을 사용하므로 launch가 부여한 namespace가
    robot_1과 robot_2의 상태 캐시를 분리한다. 배터리 검사는 선택 기능이며
    기본값은 기존 B4 동작을 보존하는 ``battery_required=false``이다.
    """

    def __init__(self):
        # 파라미터는 로봇별 namespace와 A1/B1에서 전달하는 토픽 경로를 결정한다.
        super().__init__('b4_risk_node')
        p = self.declare_parameter

        self.robot_id = str(p('robot_id', 'robot_1').value)
        self.scan_topic = str(p('scan_topic', '').value)
        self.front_scan_topic = str(p('front_scan_topic', '').value)
        self.rear_scan_topic = str(p('rear_scan_topic', '').value)
        self.front_topic = str(p('front_range_topic', '').value)
        self.rear_topic = str(p('rear_range_topic', '').value)
        self.max_linear = float(p('max_linear_m_s', 0.67).value)
        self.max_angular = float(p('max_angular_rad_s', 0.50).value)
        self.stop_distance = float(p('stop_distance_m', 0.50).value)
        self.slowdown_distance = float(p('slowdown_distance_m', 1.00).value)
        self.sensor_ttl = float(p('sensor_stale_s', 0.25).value)
        self.loc_ttl = float(p('localization_stale_s', 1.0).value)
        self.corridor_ttl = float(p('corridor_stale_s', 1.0).value)
        self.battery_required = bool(p('battery_required', False).value)
        self.battery_topic = str(p('battery_topic', 'battery_state').value)
        self.battery_ttl = float(p('battery_stale_s', 0.5).value)
        # LOW는 22% 이하로 확정되었지만 YAML에서 조정할 수 있도록
        # 파라미터로 읽는다. CRITICAL은 팀 정책이 정해지지 않아 비활성화한다.
        self.battery_low_percent = float(p('battery_low_percent', 22.0).value)
        self.battery_critical_percent = float(p('battery_critical_percent', -1.0).value)
        self.battery_low_action_level = int(p('battery_low_action_level', -1).value)
        self.battery_critical_action_level = int(p('battery_critical_action_level', -1).value)
        self.sector_width = math.radians(float(p('sector_half_width_deg', 30.0).value))
        self.front = self.rear = self.localization = self.corridor = None
        self.battery = None
        self.last_battery_risk = None

        # 값 자체와 수신 시각을 함께 저장해 메시지 내용과 wall-clock 신선도를 모두 확인한다.
        self.front_time = self.rear_time = self.loc_time = self.corridor_time = None
        self.battery_time = None
        self._sensor_clock = None
        self._distance_stamps = {}
        self._pending_scans = {}
        self.session = str(uuid.uuid4())
        self.revision = 0
        base = f'/ax/{self.robot_id}'
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)

        # 상태 입력은 최신 한 건을 안정적으로 받고, 센서 입력은 SensorData에 맞춰 처리한다.
        self.publisher = self.create_publisher(SafetyState, base + '/safety/state', state_qos)
        self.create_subscription(LocalizationHealth, base + '/localization/health', self.on_loc, state_qos)
        self.create_subscription(CorridorObservationList, base + '/perception/corridor_observation', self.on_corridor, state_qos)
        self.create_subscription(BatteryState, self.battery_topic, self.on_battery, sensor_qos)
        if self.scan_topic:
            self.create_subscription(LaserScan, self.scan_topic, self.on_scan,
                                     sensor_qos)
        if self.front_scan_topic:
            self.create_subscription(LaserScan, self.front_scan_topic, self.on_front_scan,
                                     sensor_qos)
        if self.rear_scan_topic:
            self.create_subscription(LaserScan, self.rear_scan_topic, self.on_rear_scan,
                                     sensor_qos)
        if self.front_topic:
            self.create_subscription(Range, self.front_topic, self.on_front,
                                     sensor_qos)
        if self.rear_topic:
            self.create_subscription(Range, self.rear_topic, self.on_rear,
                                     sensor_qos)
        self.create_timer(
            0.1,
            self._tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info('B4 initialized: sensor subscriptions only on explicitly configured topics')


    def fresh(self, received, ttl):
        # monotonic 시계는 시스템 시간이 바뀌어도 timeout 판단이 흔들리지 않게 한다.
        return received is not None and 0.0 <= boottime_seconds() - received <= ttl


    def recent_stamp(self, stamp, limit):
        # ROS timestamp도 별도로 확인해 지연된 메시지가 새로 도착한 것처럼 보이지 않게 한다.
        stamp_value = stamp_seconds(stamp)
        current = self.get_clock().now().nanoseconds / 1e9
        return stamp_value > 0 and math.isfinite(current) and 0 <= current - stamp_value <= limit


    def on_scan(self, msg):
        self._receive_scan(msg, (('front', 0.0), ('rear', math.pi)))

    def on_front_scan(self, msg):
        self._receive_scan(msg, (('front', 0.0),))

    def on_rear_scan(self, msg):
        # A dedicated rear scan is already expressed in the rear sensor frame.
        self._receive_scan(msg, (('rear', 0.0),))

    def on_front(self, msg):
        self._receive_range(msg, 'front')

    def on_rear(self, msg):
        self._receive_range(msg, 'rear')

    def _sensor_now(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self._sensor_clock is not None and now < self._sensor_clock:
            self._pending_scans.clear()
            self._distance_stamps.clear()
            self.front = self.rear = self.front_time = self.rear_time = None
        self._sensor_clock = now
        return now

    def _store_distance(self, side, distance, stamp, received):
        if stamp <= self._distance_stamps.get(side, 0.0):
            return
        self._distance_stamps[side] = stamp
        setattr(self, side, distance)
        setattr(self, side + '_time', received)

    def _accept_scan(self, msg, sides, stamp, received, now):
        if stamp <= 0.0 or not 0.0 <= now - stamp <= self.sensor_ttl:
            return
        for side, target in sides:
            distance = minimum_sector(msg, target, self.sector_width)
            self._store_distance(side, distance, stamp, received)

    def _flush_pending_scans(self, now, wall):
        for sides, (msg, stamp, received) in tuple(self._pending_scans.items()):
            if not 0.0 <= wall - received <= self.sensor_ttl:
                del self._pending_scans[sides]
            elif stamp <= now:
                del self._pending_scans[sides]
                self._accept_scan(msg, sides, stamp, received, now)

    def _receive_scan(self, msg, sides):
        now, received = self._sensor_now(), boottime_seconds()
        self._flush_pending_scans(now, received)
        stamp = stamp_seconds(msg.header.stamp)
        if now > 0.0 and 0.0 < stamp - now <= self.sensor_ttl:
            # A scan may arrive before the ROS clock tick for the same Gazebo step.
            # Hold one scan per input and keep its original receive deadline.
            pending = self._pending_scans.get(sides)
            if pending is None or stamp > pending[1]:
                self._pending_scans[sides] = (msg, stamp, received)
        else:
            self._accept_scan(msg, sides, stamp, received, now)

    def _receive_range(self, msg, side):
        now = self._sensor_now()
        stamp = stamp_seconds(msg.header.stamp)
        if stamp > 0.0 and 0.0 <= now - stamp <= self.sensor_ttl:
            distance = msg.range if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range else None
            self._store_distance(side, distance, stamp, boottime_seconds())

    def _tick(self):
        now = self._sensor_now()
        self._flush_pending_scans(now, boottime_seconds())
        for side, stamp in self._distance_stamps.items():
            if not 0.0 <= now - stamp <= self.sensor_ttl:
                # Keep the last stamp so delayed older input cannot refresh this side.
                setattr(self, side, None)
                setattr(self, side + '_time', None)
        self.publish_state()


    def on_loc(self, msg):
        # 위치 상태와 수신 시각을 저장하며, 실제 유효성 판정은 publish_state에서 수행한다.
        self.localization, self.loc_time = msg, boottime_seconds()


    def on_corridor(self, msg):
        # B3 통로 관측을 저장한다. 관측의 robot_id·revision·timestamp는 나중에 다시 확인한다.
        self.corridor, self.corridor_time = msg, boottime_seconds()


    def on_battery(self, msg):
        """가장 최근 BatteryState를 저장한다.

        수신 즉시 허가로 바꾸지 않고 publish_state에서 timestamp, present,
        잔량과 충전 상태를 검증한다. 따라서 오래된 메시지가 남아 있어도
        안전 허가가 자동으로 유지되지 않는다.
        """

        # 상대 토픽은 launch namespace 안에서 해석된다.
        # 예를 들어 /ax/robot_1 노드는 robot_2 배터리를 받지 않는다.
        self.battery, self.battery_time = msg, boottime_seconds()


    def meta_ok(self, msg, ttl):
        # 공통 메타데이터가 유효하고 revision/session이 있으며 최근 timestamp인지 확인한다.
        if (msg is None or not msg.meta.valid or msg.meta.schema_version != 1 or
                not msg.meta.source_id or not msg.meta.revision or
                not msg.meta.source_session_id):
            return False
        return self.recent_stamp(msg.meta.header.stamp, ttl)


    def publish_state(self):
        """센서 스냅샷을 검증하고 B4 결정과 SafetyState를 발행한다.

        LOW는 현재 정책상 경고만 기록한다. 반면 누락, stale, NaN, 범위
        오류는 기존 UNKNOWN 안전 경로를 유지한다. 감속·정지 동작은
        팀 정책이 확정되기 전까지 action level을 통해 자동 적용하지 않는다.
        """

        # 1) 입력을 검증하고 2) 순수 규칙 엔진에 전달한 뒤
        # 3) A4가 사용할 SafetyState와 차단 사유를 발행한다.
        loc_valid = (self.localization is not None and self.localization.robot_id == self.robot_id
                     and self.meta_ok(self.localization, self.loc_ttl)
                     and self.localization.state == LocalizationHealth.OK)
        corridor_valid = (self.corridor is not None and self.corridor.robot_id == self.robot_id
                          and self.meta_ok(self.corridor, self.corridor_ttl)
                          and bool(self.corridor.observations)
                          and all(self.meta_ok(obs, self.corridor_ttl)
                                  and obs.robot_id == self.robot_id and obs.position_valid
                                  and obs.observation != obs.UNKNOWN for obs in self.corridor.observations))

        # 수신 시각과 ROS timestamp를 모두 확인해 늦게 도착한 입력이 유효해지지 않게 한다.
        front_fresh = self.fresh(self.front_time, self.sensor_ttl)
        rear_fresh = self.fresh(self.rear_time, self.sensor_ttl)
        now_s = self.get_clock().now().nanoseconds / 1e9
        battery = assess_battery(
            self.battery, now_s, self.battery_ttl,
            # A missing/stale receive record must not silently become the
            # policy-neutral NORMAL result used when battery enforcement is
            # disabled.
            required=self.battery_required,
            low_percent=self.battery_low_percent,
            critical_percent=self.battery_critical_percent)
        battery_action_level = -1
        if battery.risk == 'LOW':
            battery_action_level = self.battery_low_action_level
        elif battery.risk == 'CRITICAL':
            battery_action_level = self.battery_critical_action_level

        # LOW는 공통 reason code를 임의로 확장하지 않는 경고 상태다.
        # 상태가 바뀌는 순간에만 로그를 남겨 운영자가 변화를 확인한다.
        if battery.risk != self.last_battery_risk:
            if battery.risk == 'LOW':
                self.get_logger().warning(
                    'Battery LOW warning: state of charge is at or below 22%')
            elif self.last_battery_risk == 'LOW' and battery.risk == 'NORMAL':
                self.get_logger().info('Battery LOW warning cleared')
            self.last_battery_risk = battery.risk
        inputs = RiskInputs(front_sensor_valid=front_fresh and self.front is not None,
                            rear_sensor_valid=rear_fresh and self.rear is not None,
                            sensor_fresh=front_fresh,
                            localization_valid=loc_valid,
                            localization_fresh=self.fresh(self.loc_time, self.loc_ttl),
                            corridor_valid=corridor_valid and self.fresh(self.corridor_time, self.corridor_ttl),
                            obstacle_distance_m=self.front, rear_distance_m=self.rear,
                            max_linear_m_s=self.max_linear, max_angular_rad_s=self.max_angular,
                            stop_distance_m=self.stop_distance,
                            slowdown_distance_m=self.slowdown_distance,
                            battery_required=self.battery_required,
                            battery_valid=battery.valid and battery.fresh,
                            battery_risk=battery.risk,
                            battery_reason_code=battery.reason_code,
                            battery_action_level=battery_action_level)
        result = assess_risk(inputs)

        # 매 발행마다 session/revision을 갱신해 A4가 오래된 상태와 새 상태를 구분한다.
        msg = SafetyState()
        msg.meta.header.stamp = self.get_clock().now().to_msg()
        msg.meta.schema_version = 1
        msg.meta.source_id = 'b4_risk_node'
        msg.meta.source_session_id = self.session
        self.revision += 1
        msg.meta.revision = self.revision

        # 위험 신호라도 판단 결과는 발행. 센서 결손이면 meta.valid=false로 추가 차단.
        msg.meta.valid = result.level != UNKNOWN
        msg.meta.validity_reason = '' if msg.meta.valid else result.reason_code
        msg.robot_id = self.robot_id
        for field in ('level', 'reason_code', 'sensor_valid', 'front_sensor_valid',
                      'rear_sensor_valid', 'localization_valid', 'allow_forward',
                      'allow_backward', 'allow_rotate', 'max_linear_speed', 'max_angular_speed'):
            setattr(msg, field, getattr(result, field))
        self.publisher.publish(msg)




def main(args=None):
    # ROS executor가 센서 callback과 10 Hz publish timer를 처리하도록 노드를 실행한다.
    rclpy.init(args=args)
    node = B4RiskNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
