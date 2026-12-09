#!/usr/bin/env python3
"""D1 Nav2 adapter. Caller supplies approved IDs; no D2/A4 policy is implemented here."""
import json
import math
import os
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from unique_identifier_msgs.msg import UUID
from ax_interfaces.msg import ActuationState, LocalizationHealth
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.clock import Clock, ClockType
from rclpy.task import Future

if __package__:
    from .navigation_execution import ExecutionLedger, NavigationExecution, RetryApproval
    from .navigation_watchdog import InputWatchdog
    from .waiting_location import waiting_goal
else:
    from navigation_execution import ExecutionLedger, NavigationExecution, RetryApproval
    from navigation_watchdog import InputWatchdog
    from waiting_location import waiting_goal


class NavigationClient:
    """One robot per adapter. Executor must spin the supplied node.

    This adapter is deliberately not launched automatically: D2's authorized
    dispatch and independent A4 stop verification must be connected before operation.
    """

    STOP_STATE_MAX_AGE_NS = 300_000_000

    def __init__(self, node, robot, database, *, scan_receive_timeout_s=None):
        self.node, self.robot = node, robot
        if scan_receive_timeout_s is None:
            scan_receive_timeout_s = .5
            trial_timeout = os.environ.get('AX_D1_SCAN_RECEIVE_TIMEOUT_S')
            if trial_timeout is not None and node.get_parameter('use_sim_time').value:
                scan_receive_timeout_s = float(trial_timeout)
        self.watchdog = InputWatchdog(scan_receive_timeout_s=scan_receive_timeout_s)
        self.ledger = ExecutionLedger(database)
        self.manager = NavigationExecution(self.ledger)
        self.client = ActionClient(node, NavigateToPose, '/ax/' + robot + '/navigate_to_pose')
        self.result_service = node.create_client(NavigateToPose.Impl.GetResultService,
            '/ax/' + robot + '/navigate_to_pose/_action/get_result')
        self.pending_reconciliation = None
        self.handles = {}
        self.current = None
        self.retry_deadline = None
        self.arrival = None
        self.terminal_anchor = None
        self.actuation = None
        self.actuation_cursor = None
        self.retired_actuation_sessions = set()
        self.last_stop_clock = None
        root = '/ax/' + robot
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions = [node.create_subscription(LocalizationHealth,
            root + '/localization/health', self._health, state_qos),
            node.create_subscription(ActuationState, root + '/safety/actuation_state',
                                     self._actuation, state_qos)]
        # Freshness needs the newest scan; queued historical scans cannot make a delayed callback current.
        scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for source in ('front', 'rear'):
            self.subscriptions.append(node.create_subscription(LaserScan,
                root + '/sensors/' + source + '_lidar/scan_filtered',
                lambda message, source=source: self._scan(source, message), scan_qos))
        self.timer = node.create_timer(.05, self._supervise,
            clock=Clock(clock_type=ClockType.STEADY_TIME))

    @staticmethod
    def _boot():
        return time.clock_gettime(time.CLOCK_BOOTTIME)

    @staticmethod
    def _stamp(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def _health(self, message):
        valid = (message.robot_id == self.robot and message.meta.valid
                 and message.state == LocalizationHealth.OK)
        self._observe_input('localization', message.meta.header.stamp, valid)

    def _scan(self, source, message):
        valid = (message.header.frame_id.startswith(self.robot + '/')
                 and bool(message.ranges) and math.isfinite(message.range_min)
                 and math.isfinite(message.range_max) and 0 <= message.range_min < message.range_max
                 and all(not math.isnan(v) and v != -math.inf and v >= 0 for v in message.ranges))
        self._observe_input(source, message.header.stamp, valid)

    def _observe_input(self, source, stamp, valid):
        clock = self.node.get_clock()
        sim_now = clock.now().nanoseconds * 1e-9 if clock.ros_time_is_active else None
        self.watchdog.observe(source, self._stamp(stamp), self._boot(), valid, sim_now=sim_now)
        self._supervise()

    def _input_reason(self):
        return self.watchdog.reason(self.node.get_clock().now().nanoseconds * 1e-9, self._boot())

    def readiness_reason(self):
        """Report why new navigation is unavailable, without reserving or sending a goal."""
        reason = self._input_reason()
        if reason:
            return reason
        return '' if self.client.server_is_ready() else 'NAV2_SERVER_NOT_READY'

    def _stop_clock(self):
        now = self.node.get_clock().now().nanoseconds
        if now <= 0 or (self.last_stop_clock is not None and now < self.last_stop_clock):
            self.arrival = None
            self.terminal_anchor = None
            self.actuation = None
            self.actuation_cursor = None
        self.last_stop_clock = now
        return now

    def _actuation(self, message):
        now = self._stop_clock()
        meta = message.meta
        stamp = meta.header.stamp.sec * 1_000_000_000 + meta.header.stamp.nanosec
        if message.robot_id != self.robot or meta.source_id != 'a4_safety_gate':
            return
        session = meta.source_session_id
        if session in self.retired_actuation_sessions:
            return
        if (meta.schema_version != 2 or not session.strip() or not meta.revision
                or not 0 < stamp <= now):
            self.actuation = None
            return
        stop_fields = (meta.valid, message.state, message.drive_allowed)
        if self.actuation_cursor is not None:
            last_session, last_revision, last_stamp, last_stop_fields = self.actuation_cursor
            if stamp < last_stamp:
                return
            if (session == last_session and meta.revision == last_revision
                    and stop_fields != last_stop_fields):
                self.actuation = None
                return
            if session == last_session and (meta.revision < last_revision
                                            or (stamp, meta.revision) == (last_stamp, last_revision)):
                return
            if session != last_session:
                self.retired_actuation_sessions.add(last_session)
        self.actuation_cursor = (session, meta.revision, stamp, stop_fields)
        self.actuation = (message, stamp, self._boot())

    def stopped_after_arrival(self, execution_id):
        """Check current A4 stop evidence for this process's most recent Nav2 arrival."""
        return self._stopped_after(execution_id, self.arrival)

    def _stopped_after(self, execution_id, anchor):
        now = self._stop_clock()
        if (anchor is None or anchor[0] != execution_id or self.terminal_anchor != anchor
                or self.current != execution_id or self.actuation is None):
            return False
        _, arrived, received_after = anchor
        message, stamp, received = self.actuation
        return (message.meta.valid and message.state == ActuationState.STOPPED
                and arrived < stamp <= now and received > received_after
                and now - stamp <= self.STOP_STATE_MAX_AGE_NS
                and 0 <= self._boot() - received <= self.STOP_STATE_MAX_AGE_NS / 1e9)

    def _supervise(self):
        if self.pending_reconciliation is not None:
            _, _, _, deadline = self.pending_reconciliation
            if self._boot() >= deadline:
                self._end_reconciliation('RECONCILE_TIMEOUT')
        self._stop_clock()
        if not self.current:
            return
        row = self.ledger.get(self.current)
        if row['state'] not in ('SENDING', 'ACTIVE', 'CANCEL_REQUESTED'):
            return
        reason = self._input_reason()
        if not reason and self.retry_deadline is not None and self._boot() >= self.retry_deadline:
            reason = 'NAV_RETRY_TIME_EXHAUSTED'
        if reason:
            self.ledger.hold(self.robot, self.current, reason)
        if self.ledger.held(self.robot) and row['state'] == 'ACTIVE':
            try:
                self.cancel(self.current)
            except Exception as error:
                self._unknown(self.current, error)

    def submit(self, *, execution_id, assignment_id, assignment_generation, x, y, yaw, precise_stop=False,
               staging_for=''):
        return self.manager.submit(self._send, execution_id=execution_id, robot=self.robot,
            assignment_id=assignment_id, assignment_generation=assignment_generation,
            x=x, y=y, yaw=yaw, check_ready=self._check_ready, precise_stop=precise_stop,
            staging_for=staging_for)

    def submit_corridor_crossing(self, *, execution_id, assignment_id, assignment_generation,
                                 x, y, yaw, previous_execution_id, grant_id, permit_current):
        """Start the planned crossing after an intentional approach cancellation and new proof."""
        def ready():
            self._check_ready()
            if not permit_current() or not self.recovery_status(previous_execution_id)['drive_allowed']:
                raise RuntimeError('Current D3 reservation and post-stop A4 drive permission required')

        return self.manager.submit(self._send, execution_id=execution_id, robot=self.robot,
            assignment_id=assignment_id, assignment_generation=assignment_generation,
            x=x, y=y, yaw=yaw, check_ready=ready, corridor_handoff=(previous_execution_id, grant_id))

    def submit_waiting(self, location, *, map_revision, location_revision, role, regions, footprint,
                       execution_id, assignment_id, assignment_generation):
        """Validate the current registered wait before reserving or sending a Nav2 goal."""
        x, y, yaw = waiting_goal(location, map_revision=map_revision,
                                location_revision=location_revision, role=role,
                                regions=regions, footprint=footprint)
        stop_profile = ('destination' if self.robot in ('robot_1', 'robot_3')
                        and map_revision == 3 and location.location_id == 'wait_dst' else True)
        return self.submit(execution_id=execution_id, assignment_id=assignment_id,
                           assignment_generation=assignment_generation, x=x, y=y, yaw=yaw,
                           precise_stop=stop_profile)

    def _check_ready(self):
        reason = self._input_reason()
        if reason:
            raise RuntimeError('D1 inputs unavailable: ' + reason)
        # Readiness failure before reservation is safe to retry: nothing was sent.
        if not self.client.server_is_ready():
            raise RuntimeError('Nav2 action server unavailable')

    def recovery_status(self, execution_id):
        """Local evidence for D's review. Reading it never sends or releases a goal."""
        row = self.ledger.get(execution_id)
        if not row or row['robot'] != self.robot:
            raise ValueError('Execution does not belong to this robot')
        hold = self.ledger.held(self.robot)
        stopped = self._stopped_after(execution_id, self.terminal_anchor)
        return dict(execution_id=execution_id, goal_uuid=row['goal_uuid'], state=row['state'],
                    detail=row['detail'],
                    input_reason=self._input_reason(),
                    hold_reason=hold['reason'] if hold and hold['execution_id'] == execution_id else '',
                    stopped_after_terminal=stopped,
                    drive_allowed=bool(stopped and self.actuation[0].drive_allowed))

    def retry(self, *, previous_execution_id, execution_id, assignment_id, assignment_generation,
              x, y, yaw, released_hold, grant, authorized_until_boot):
        """Trusted D dispatch only: D pairs the release and its reserved grant with this failure."""
        approval = RetryApproval.from_dispatch(self.robot, previous_execution_id, released_hold,
                                               grant, authorized_until_boot)
        previous = self.get_execution(previous_execution_id)
        precise_stop = previous is not None and json.loads(previous['request']).get('precise_stop', False)

        def ready():
            self._check_ready()
            if not self.recovery_status(previous_execution_id)['drive_allowed']:
                raise RuntimeError('Fresh post-terminal A4 STOPPED and drive permission required')

        return self.manager.submit(self._send, execution_id=execution_id, robot=self.robot,
            assignment_id=assignment_id, assignment_generation=assignment_generation,
            x=x, y=y, yaw=yaw, retry=approval, check_ready=ready, precise_stop=precise_stop)

    def get_execution(self, execution_id):
        """Read this robot's persisted execution, or return None if absent."""
        row = self.ledger.get(execution_id)
        return row if row is not None and row['robot'] == self.robot else None

    def last_reconcile(self, execution_id):
        """Read the last completed reconciliation without changing execution state."""
        if self.get_execution(execution_id) is None:
            return None
        return self.ledger.last_reconciliation(execution_id)

    def reconcile(self, execution_id, *, timeout_s=10.0):
        """Ask Nav2 for the result of a persisted UUID. Never recreates a goal."""
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('Reconciliation timeout must be finite and positive')
        row = self.get_execution(execution_id)
        if not row or row['state'] in ('PREPARED', 'REJECTED'):
            raise ValueError('No owned, possibly accepted goal to reconcile')
        if self.pending_reconciliation is not None:
            raise RuntimeError('A GetResult request is pending')
        if (row['state'] in ('SENDING', 'ACTIVE', 'CANCEL_REQUESTED')
                and execution_id == self.current):
            raise RuntimeError('The live Action still owns this result')
        if not self.result_service.service_is_ready():
            raise RuntimeError('Nav2 GetResult service unavailable')
        request = NavigateToPose.Impl.GetResultService.Request()
        request.goal_id = UUID(uuid=list(bytes.fromhex(row['goal_uuid'])))
        deadline = self._boot() + timeout_s
        future = self.result_service.call_async(request)
        completion = Future()
        self.pending_reconciliation = (execution_id, future, completion, deadline)
        future.add_done_callback(self._reconciled)
        return completion

    def abandon_reconciliation(self):
        """Stop waiting for GetResult. The goal and its reservation stay intact."""
        return self._end_reconciliation('RECONCILE_ABANDONED')

    def _end_reconciliation(self, outcome):
        if self.pending_reconciliation is None:
            return False
        key, future, completion, _ = self.pending_reconciliation
        self.pending_reconciliation = None
        self.result_service.remove_pending_request(future)
        future.cancel()
        self._complete_reconciliation(key, completion, outcome)
        return True

    def _complete_reconciliation(self, key, completion, outcome, detail='', response=None):
        try:
            self.ledger.record_reconciliation(key, outcome, detail)
        except Exception as error:
            completion.set_exception(error)
            raise
        completion.set_result(response)

    def _reconciled(self, future):
        if self.pending_reconciliation is None or self.pending_reconciliation[1] is not future:
            return
        key, _, completion, _ = self.pending_reconciliation
        self.pending_reconciliation = None
        response = None
        try:
            response = future.result()
            self.ledger.record_result(key, response.status, reconciled=True,
                error_code=response.result.error_code, error_msg=response.result.error_msg)
            hold = self.ledger.held(self.robot)
            if hold and hold['execution_id'] == key and self.current in (None, key):
                self.current = key
                self._record_terminal_time(key)
        except Exception as error:
            self.node.get_logger().warning('D1 reconciliation inconclusive: ' + str(error))
            self._complete_reconciliation(key, completion, 'RECONCILE_INCONCLUSIVE', str(error),
                                          response=response)
        else:
            self._complete_reconciliation(key, completion, 'RECONCILED', response=response)

    def _record_terminal_time(self, key):
        now = self._stop_clock()
        self.terminal_anchor = (key, now, self._boot()) if now > 0 else None

    def _send(self, row):
        self.current = row['execution_id']
        self.retry_deadline = self.ledger.retry_deadline(self.current)
        self.arrival = None
        self.terminal_anchor = None
        if self.retry_deadline is not None and self._boot() >= self.retry_deadline:
            self.ledger.hold(self.robot, self.current, 'NAV_RETRY_TIME_EXHAUSTED')
            raise RuntimeError('NAV_RETRY deadline passed before transmission')
        request = json.loads(row['request'])
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = request['x'], request['y']
        goal.pose.pose.orientation.z = math.sin(request['yaw'] / 2)
        goal.pose.pose.orientation.w = math.cos(request['yaw'] / 2)
        if request.get('precise_stop'):
            share = Path(get_package_share_directory('ax_navigation'))
            tree = ('navigate_wait_destination.xml' if request['precise_stop'] == 'destination'
                    else 'navigate_wait.xml')
            goal.behavior_tree = str(share / 'config' / tree)
        future = self.client.send_goal_async(goal,
            goal_uuid=UUID(uuid=list(bytes.fromhex(row['goal_uuid']))))
        future.add_done_callback(lambda done: self._accepted(row['execution_id'], done))

    def _unknown(self, key, error):
        row = self.ledger.get(key)
        if row and row['state'] not in self.ledger.TERMINAL:
            self.ledger.transition(key, row['state'], 'UNKNOWN', str(error))
        self.node.get_logger().error('D1 execution unresolved: ' + key + ': ' + str(error))

    def _accepted(self, key, future):
        try:
            handle = future.result()
            self.manager.accepted(key, handle.accepted)
            if handle.accepted:
                self.handles[key] = handle
                handle.get_result_async().add_done_callback(lambda done: self._result(key, done))
                self._supervise()  # Covers input loss while goal acceptance was pending.
            else:
                self._record_terminal_time(key)
        except Exception as error:
            self._unknown(key, error)

    def _result(self, key, future):
        try:
            result = future.result()
            self.manager.result(key, result.status, error_code=result.result.error_code,
                                error_msg=result.result.error_msg)
            if result.status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                 GoalStatus.STATUS_CANCELED):
                self._record_terminal_time(key)
            # ARRIVED is Nav2 success only. No STOPPED or manipulation permit is issued.
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                self.arrival = self.terminal_anchor
                self.node.get_logger().info('D1 ARRIVED; independent A4 stop confirmation required')
            self.handles.pop(key, None)
        except Exception as error:
            self._unknown(key, error)

    def cancel(self, execution_id):
        if execution_id not in self.handles:
            raise ValueError('No live owned goal handle; reconcile persisted UUID first')
        self.manager.cancel(execution_id, self._send_cancel)

    def _send_cancel(self, row):
        self.handles[row['execution_id']].cancel_goal_async().add_done_callback(
            lambda done: self._cancel_response(row['execution_id'], done))

    def _cancel_response(self, key, future):
        try:
            row = self.ledger.get(key)
            # Terminal result can race the cancellation acknowledgment.
            if row['state'] == 'CANCEL_REQUESTED':
                expected = row['goal_uuid']
                accepted = any(bytes(item.goal_id.uuid).hex() == expected
                               for item in future.result().goals_canceling)
                self.manager.cancel_response(key, accepted)
                if not accepted and self.ledger.held(self.robot):
                    self._unknown(key, 'INPUT_CANCEL_REJECTED')
        except Exception as error:
            self._unknown(key, error)

    def close(self):
        self.abandon_reconciliation()
        self.node.destroy_client(self.result_service)
        self.node.destroy_timer(self.timer)
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        self.client.destroy()
        self.ledger.close()
