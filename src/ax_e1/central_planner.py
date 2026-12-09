"""Read fleet snapshots, validate one draft per snapshot and submit it to D4."""

from concurrent.futures import ThreadPoolExecutor
import json
import subprocess
import time
from uuid import uuid4

from ax_interfaces.msg import AgentDecision, AgentPlan, AgentReasoningState
from ax_interfaces.msg import AgentReceiveState, AgentReceiveStateList, FleetSnapshot, GroupTaskStatus
from ax_interfaces.msg import OperationMode
from jsonschema import ValidationError
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from .inference_adapter import PROMPT, infer
from .planning import SCHEMA, validate_draft


AGENT = 'agent_central'
ROOT = '/ax/fleet/agent'
TTL_NS = 3_000_000_000
STATE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVENT = QoSProfile(depth=50)


def fresh(meta, now_ns):
    stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
    return (meta.valid and meta.schema_version == 1 and meta.revision > 0
            and bool(meta.source_id and meta.source_session_id)
            and stamp > 0 and 0 <= now_ns - stamp < TTL_NS)


class CentralPlanner(Node):
    def __init__(self):
        super().__init__('e1_central_planner')
        self.team = self.declare_parameter('team_id', 'team_1').value
        self.model = self.declare_parameter('model_id', '').value
        self.command = json.loads(self.declare_parameter('inference_argv_json', '[]').value)
        self.timeout = self.declare_parameter('inference_timeout_s', 1.5).value
        self.predicates = json.loads(self.declare_parameter('predicates_json', '{}').value)
        if (not self.team or not isinstance(self.command, list)
                or not all(isinstance(arg, str) and arg for arg in self.command)
                or not isinstance(self.predicates, dict)
                or any(owner not in 'ABCD' or len(owner) != 1 or not isinstance(values, list)
                       or any(not isinstance(value, str) for value in values)
                       for owner, values in self.predicates.items())
                or not 0 < self.timeout < 3):
            raise ValueError('Invalid central planner configuration')
        self.session = uuid4().hex
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.snapshot = self.receiver = self.pending = self.awaiting = None
        self.attempted = 0
        self.status = AgentReasoningState.DISABLED
        self.latency = 0.
        self.revision = 0
        self.plan_pub = self.create_publisher(AgentPlan, ROOT + '/' + AGENT + '/plan', EVENT)
        self.state_pub = self.create_publisher(
            AgentReasoningState, ROOT + '/' + AGENT + '/reasoning_state', STATE)
        self.create_subscription(FleetSnapshot, ROOT + '/snapshot',
                                 lambda msg: self.receive('snapshot', msg), STATE)
        self.create_subscription(AgentReceiveStateList, ROOT + '/receive_state',
                                 lambda msg: self.receive('receiver', msg), STATE)
        self.create_subscription(AgentDecision, ROOT + '/decision', self.decision, EVENT)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.1, self.tick, clock=self.steady)
        self.create_timer(1., self.publish_state, clock=self.steady)

    def receive(self, name, message):
        previous = getattr(self, name)
        if previous and message.meta.source_session_id == previous[0].meta.source_session_id:
            if message.meta.revision < previous[0].meta.revision:
                return
            if name == 'snapshot' and message.snapshot_id < previous[0].snapshot_id:
                return
        setattr(self, name, (message, time.monotonic()))

    def active_inputs(self):
        clock = self.get_clock().now().nanoseconds
        wall = time.monotonic()
        if not all(row and 0 <= wall - row[1] < 3 and fresh(row[0].meta, clock)
                   for row in (self.snapshot, self.receiver)):
            return None
        snapshot, receivers = self.snapshot[0], self.receiver[0]
        mode = snapshot.mode
        if (not snapshot.snapshot_id or not fresh(mode.meta, clock) or mode.restoring
                or mode.system_state != OperationMode.SYSTEM_NORMAL
                or mode.mode not in (OperationMode.ADVISORY, OperationMode.ASSISTED)
                or snapshot.missing_sources or not fresh(snapshot.inventory.meta, clock)):
            return None
        matches = [receiver for receiver in receivers.agents if receiver.sender_agent_id == AGENT]
        if (len(matches) != 1 or matches[0].state not in
                (AgentReceiveState.ACTIVE, AgentReceiveState.RECOVERY_SHADOW)
                or not matches[0].agent_receive_generation):
            return None
        return snapshot, matches[0]

    def tick(self):
        inputs = self.active_inputs()
        if self.pending:
            future, identity, started, context = self.pending
            if not future.done():
                return
            self.pending = None
            self.latency = time.monotonic() - started
            if not inputs or self.identity(*inputs) != identity:
                self.set_status(AgentReasoningState.FALLBACK)
                return
            try:
                draft = validate_draft(future.result(), context)
            except (ValueError, ValidationError, TypeError, KeyError, OSError,
                    subprocess.SubprocessError) as error:
                self.get_logger().warning(f'Central draft discarded: {type(error).__name__}')
                self.set_status(AgentReasoningState.FALLBACK)
                return
            if draft['decision'] == 'NO_ACTION':
                self.set_status(AgentReasoningState.IDLE)
                return
            plan = AgentPlan(sender_agent_id=AGENT, agent_session_id=self.session,
                             agent_receive_generation=identity[3], plan_id='plan-' + str(uuid4()),
                             plan_revision=1, schema_version=1)
            set_message_fields(plan, {key: value for key, value in draft.items() if key != 'decision'})
            self.plan_pub.publish(plan)
            self.awaiting = (plan.plan_id, plan.snapshot_id, time.monotonic() + 3.)
            self.set_status(AgentReasoningState.VALIDATING)
            return
        if not inputs:
            self.awaiting = None
            self.set_status(AgentReasoningState.DISABLED)
            return
        if self.awaiting:
            if time.monotonic() >= self.awaiting[2]:
                self.awaiting = None
                self.set_status(AgentReasoningState.FALLBACK)
            return
        snapshot, receiver = inputs
        if snapshot.snapshot_id <= self.attempted:
            return
        self.attempted = snapshot.snapshot_id
        context = self.planning_context(snapshot)
        if not context['tasks']:
            self.set_status(AgentReasoningState.IDLE)
            return
        payload = dict(prompt=PROMPT, schema=SCHEMA, context=context,
                       snapshot=message_to_ordereddict(snapshot))
        view = payload['snapshot']
        scoped_tasks = [task for task in view['tasks'] if task['task_id'] in context['tasks']]
        task_robots = {task[role] for task in scoped_tasks
                       for role in ('manipulator_robot_id', 'transporter_robot_id') if task[role]}
        object_ids = {task['object_id'] for task in scoped_tasks}
        hold_ids = {identifier for task in scoped_tasks for identifier in task['hold_ids']}
        failures = {task['failure_event_id'] for task in scoped_tasks if task['failure_event_id']}
        view['tasks'] = scoped_tasks
        view['inventory']['items'] = [item for item in view['inventory']['items'] if item['object_id'] in object_ids]
        view['candidate_sets'] = [group for group in view['candidate_sets']
                                  if group['object_id'] in object_ids and group['robot_id'] in task_robots]
        view['holds'] = [hold for hold in view['holds'] if hold['hold_id'] in hold_ids]
        view['open_failures'] = [failure for failure in view['open_failures']
                                 if failure['failure_event_id'] in failures]
        started = time.monotonic()
        self.pending = (self.pool.submit(infer, self.command, self.model, payload, self.timeout),
                        self.identity(snapshot, receiver), started, context)
        self.set_status(AgentReasoningState.REASONING)

    def identity(self, snapshot, receiver):
        return (snapshot.meta.source_session_id, snapshot.snapshot_id, snapshot.mode.mode,
                receiver.agent_receive_generation, receiver.state,
                self.receiver[0].meta.source_session_id)

    def planning_context(self, snapshot):
        allowed = (GroupTaskStatus.QUEUED, GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)
        return dict(snapshot_id=snapshot.snapshot_id, usable=True, team_id=self.team,
                    tasks={
                        task.task_id: {'object_id': task.object_id,
                                       'assignment': {'MANIPULATOR': task.manipulator_robot_id,
                                                      'TRANSPORTER': task.transporter_robot_id}}
                        for task in snapshot.tasks if task.team_id == self.team and task.state in allowed
                        and not task.hold_ids and not task.deferred},
                    locations={loc.location_id: loc.purpose for loc in snapshot.inventory.locations
                               if loc.location_revision and loc.map_revision == snapshot.inventory.map_revision
                               and loc.state not in (loc.UNKNOWN, loc.INACTIVE)},
                    robot_roles={robot.robot_id: robot.role for robot in snapshot.robots
                                 if robot.role in ('MANIPULATOR', 'TRANSPORTER')},
                    predicates=self.predicates)

    def decision(self, message):
        if (not self.awaiting or message.sender_agent_id != AGENT or message.plan_revision != 1
                or (message.plan_id, message.snapshot_id) != self.awaiting[:2]):
            return
        states = {message.ACCEPTED: AgentReasoningState.ACCEPTED,
                  message.REJECTED: AgentReasoningState.REJECTED,
                  message.RECORDED_ONLY: AgentReasoningState.IDLE}
        if message.decision in states:
            self.awaiting = None
            self.set_status(states[message.decision])

    def set_status(self, status):
        if self.status != status:
            self.status = status
            self.publish_state()

    def publish_state(self):
        now = self.get_clock().now()
        if not now.nanoseconds:
            return
        self.revision += 1
        message = AgentReasoningState(sender_agent_id=AGENT, state=self.status,
                                      model_id=self.model, last_latency_s=self.latency)
        message.meta.header.stamp = now.to_msg()
        message.meta.schema_version = 1
        message.meta.source_id = AGENT
        message.meta.source_session_id = self.session
        message.meta.revision = self.revision
        message.meta.valid = True
        self.state_pub.publish(message)


def main():
    rclpy.init()
    node = None
    try:
        node = CentralPlanner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.pool.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()
