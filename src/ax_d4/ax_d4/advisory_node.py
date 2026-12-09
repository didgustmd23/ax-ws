"""Build a development fleet snapshot and record central plans in advisory mode."""

from copy import deepcopy
import json
import math
import sqlite3
import time
from pathlib import Path
from uuid import uuid4

from ax_interfaces.msg import (
    ActuationState, AgentDecision, AgentPlan, AgentProposal, AgentReasoningState,
    AgentReceiveState, AgentReceiveStateList,
    BudgetGrant, CandidateSetList, CorridorStateList, FleetSnapshot, GroupTaskList, GroupTaskStatus,
    InventorySnapshot, LoadState, LocalizationHealth, OperationMode, RobotSummary, SafetyState,
)
from ax_e1.planning import validate_draft
from ax_interfaces.srv import QueryBudget, SetOperationMode
from jsonschema import ValidationError
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict


ROOT = '/ax/dev/team_sim/agent'
AGENT = 'agent_central'
STATE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVENT = QoSProfile(depth=50)
ARM_ROBOTS = {'robot_1', 'robot_3'}


class AdvisoryFleet(Node):
    def __init__(self):
        super().__init__('d4_team_advisory')
        self.robots = self.declare_parameter('robot_ids', ['robot_1', 'robot_2']).value
        task_topic = self.declare_parameter('tasks_topic', '/ax/dev/team_sim/fleet_tasks').value
        self.team_id = self.declare_parameter('team_id', 'team_1').value
        configured_mode = self.declare_parameter('agent_mode', 'advisory').value
        choices = {'off': OperationMode.OFF, 'advisory': OperationMode.ADVISORY}
        if configured_mode not in choices:
            raise ValueError('The development Agent mode is off or advisory')
        self.agent_mode = choices[configured_mode]
        self.predicates = json.loads(self.declare_parameter('predicates_json', '{}').value)
        database = self.declare_parameter('database', '').value
        store = self.declare_parameter('d2_store', '').value
        corridor_store = self.declare_parameter('d3_store', '').value
        budget_store = self.declare_parameter('budget_store', '').value
        self.task_db = Path(store).resolve().as_uri() + '?mode=ro' if store else None
        if not database or not task_topic.startswith('/ax/dev/'):
            raise ValueError('The advisory fleet requires a database and a development task topic')
        self.db = sqlite3.connect(Path(database))
        self.db.execute('CREATE TABLE IF NOT EXISTS snapshots (id INTEGER PRIMARY KEY, digest TEXT)')
        self.db.execute('CREATE TABLE IF NOT EXISTS plans (id TEXT PRIMARY KEY, body TEXT, decision INTEGER, reason TEXT)')
        self.db.execute('CREATE TABLE IF NOT EXISTS proposals (id TEXT PRIMARY KEY, body TEXT, decision INTEGER, reason TEXT)')
        self.db.execute('''CREATE TABLE IF NOT EXISTS reasoning (
            agent TEXT NOT NULL, session TEXT NOT NULL, revision INTEGER NOT NULL,
            stamp_ns INTEGER NOT NULL, state INTEGER NOT NULL, model TEXT NOT NULL, latency_s REAL NOT NULL,
            PRIMARY KEY(agent, session, revision))''')
        self.db.execute('''CREATE TABLE IF NOT EXISTS wait_cycles (
            snapshot_id INTEGER NOT NULL, session TEXT NOT NULL, observed_at_ns INTEGER NOT NULL,
            cycles TEXT)''')
        self.db.execute('''CREATE TABLE IF NOT EXISTS mode_requests (
            id TEXT PRIMARY KEY, body TEXT NOT NULL, accepted INTEGER NOT NULL, reason TEXT NOT NULL)''')
        self.db.execute('''CREATE TABLE IF NOT EXISTS mode_transitions (
            session TEXT NOT NULL, started_ns INTEGER NOT NULL, request_id TEXT, mode INTEGER NOT NULL)''')
        self.db.commit()
        self.session = uuid4().hex
        self.generation = time.time_ns()
        self.current = None
        self.current_at = 0.
        with self.db:
            self.db.execute('INSERT INTO mode_transitions VALUES (?, ?, NULL, ?)',
                            (self.session, time.time_ns(), self.agent_mode))
        self.inputs = {}
        self.reasoning_previous = {}
        self.waits = None
        self.policy = None
        self.last_cycles = object()
        if corridor_store:
            from .development_waits import DevelopmentWaits

            self.waits = DevelopmentWaits(corridor_store, Path(database).with_name('waits.sqlite'), self.robots)
        if budget_store:
            from .w5_policy import W5PolicyLedger

            self.policy = W5PolicyLedger(budget_store, read_only=True)
        self.snapshot_pub = self.create_publisher(FleetSnapshot, ROOT + '/snapshot', STATE)
        self.receiver_pub = self.create_publisher(AgentReceiveStateList, ROOT + '/receive_state', STATE)
        self.decision_pub = self.create_publisher(AgentDecision, ROOT + '/decision', EVENT)
        self.scoped = {}
        self.watch('tasks', GroupTaskList, task_topic)
        self.watch('inventory', InventorySnapshot, '/ax/dev/d2/inventory')
        self.watch('corridors', CorridorStateList, '/ax/fleet/corridor/state')
        for robot in self.robots:
            robot_agent = 'agent_' + robot
            self.scoped[robot] = self.create_publisher(FleetSnapshot, ROOT + '/' + robot + '/snapshot', STATE)
            self.create_subscription(AgentProposal, ROOT + '/' + robot_agent + '/proposal',
                                     lambda msg, target=robot: self.on_proposal(target, msg), EVENT)
            base = f'/ax/{robot}'
            self.watch((robot, 'safety'), SafetyState, base + '/safety/state')
            self.watch((robot, 'actuation'), ActuationState, base + '/safety/actuation_state')
            self.watch((robot, 'localization'), LocalizationHealth, base + '/localization/health')
            if robot in ARM_ROBOTS:
                self.watch((robot, 'candidates'), CandidateSetList, base + '/manipulation/candidates')
            else:
                self.watch((robot, 'load'), LoadState, base + '/load/state')
        self.create_subscription(AgentPlan, ROOT + '/' + AGENT + '/plan', self.on_plan, EVENT)
        self.create_subscription(AgentReasoningState, ROOT + '/' + AGENT + '/reasoning_state',
                                 self.on_reasoning, STATE)
        self.create_service(SetOperationMode, ROOT + '/set_mode', self.set_mode)
        if self.policy is not None:
            self.create_service(QueryBudget, ROOT + '/query_budget', self.query_budget)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1., self.publish, clock=self.steady)

    def watch(self, key, msg_type, topic):
        self.create_subscription(msg_type, topic, lambda msg: self.receive(key, msg), STATE)

    def set_mode(self, request, response):
        if not request.request_id or len(request.request_id) > 128 or len(request.reason) > 512:
            response.reason_code = 'SCHEMA_INVALID'
            return response
        body = json.dumps((request.mode, request.reason))
        existing = self.db.execute('SELECT body, accepted, reason FROM mode_requests WHERE id=?',
                                   (request.request_id,)).fetchone()
        if existing:
            if existing[0] == body:
                response.accepted, response.reason_code = bool(existing[1]), existing[2]
            else:
                response.reason_code = 'DUPLICATE_REQUEST'
            return response
        allowed = request.mode in (OperationMode.OFF, OperationMode.ADVISORY)
        reason = 'OK' if allowed else 'PERMISSION_DENIED'
        changed = allowed and request.mode != self.agent_mode
        with self.db:
            self.db.execute('INSERT INTO mode_requests VALUES (?, ?, ?, ?)',
                            (request.request_id, body, int(allowed), reason))
            if changed:
                self.db.execute('INSERT INTO mode_transitions VALUES (?, ?, ?, ?)',
                                (self.session, time.time_ns(), request.request_id, request.mode))
        if changed:
            self.agent_mode = request.mode
            self.generation += 1
            self.current = None
        response.accepted, response.reason_code = allowed, reason
        return response

    def query_budget(self, request, response):
        if (not request.request_id or not (request.task_id or request.recovery_context_id)
                or any(len(value) > 128 for value in (request.request_id, request.task_id,
                                                       request.recovery_context_id))):
            response.reason_code = 'SCHEMA_INVALID'
            return response
        try:
            records = self.policy.budget_records(request.recovery_context_id, request.task_id)
        except (sqlite3.Error, ValueError):
            response.reason_code = 'PRECONDITION_FAILED'
            return response
        response.found = bool(records)
        response.reason_code = 'OK' if records else 'TARGET_OUT_OF_SCOPE'
        response.grants = [BudgetGrant(**record['grant']) for record in records]
        response.used_attempts = [record['used_attempts'] for record in records]
        response.uncertain_attempts = [record['uncertain_attempts'] for record in records]
        response.used_time_s = [record['used_time_s'] for record in records]
        response.frozen = any(record['frozen'] for record in records)
        return response

    def on_reasoning(self, message):
        meta = message.meta
        stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
        latency = message.last_latency_s
        if (message.sender_agent_id != AGENT or meta.source_id != AGENT or not meta.source_session_id
                or not meta.valid or meta.schema_version != 1 or meta.revision <= 0
                or message.state > AgentReasoningState.FALLBACK or len(message.model_id) > 256
                or not math.isfinite(latency) or latency < 0
                or stamp <= 0 or not 0 <= self.get_clock().now().nanoseconds - stamp < 3_000_000_000):
            return
        session = meta.source_session_id
        previous = self.reasoning_previous.get(session)
        status = message.state, message.model_id, latency
        if previous is not None and (meta.revision <= previous[0] or status == previous[1]):
            return
        with self.db:
            self.db.execute('INSERT OR IGNORE INTO reasoning VALUES (?, ?, ?, ?, ?, ?, ?)',
                            (AGENT, session, meta.revision, stamp, *status))
        if previous is None and len(self.reasoning_previous) >= 64:
            self.reasoning_previous.pop(next(iter(self.reasoning_previous)))
        self.reasoning_previous[session] = meta.revision, status

    def receive(self, key, message):
        previous = self.inputs.get(key)
        if previous and previous[0].meta.source_session_id == message.meta.source_session_id:
            if message.meta.revision < previous[0].meta.revision:
                return
        self.inputs[key] = (message, time.monotonic())

    def latest(self, key, now_ns, ttl=3., schema=1):
        row = self.inputs.get(key)
        if row:
            message, received = row
            meta = message.meta
            stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
            if (meta.valid and meta.schema_version == schema and meta.revision > 0
                    and meta.source_id and meta.source_session_id and stamp > 0
                    and 0 <= now_ns - stamp < ttl * 10**9 and 0 <= time.monotonic() - received < ttl):
                return message
        return None

    def get_id(self, snapshot, selected):
        # A health heartbeat can replace evidence without changing the fleet plan context.
        sources = [(value.meta.source_id, value.meta.source_session_id) for value in selected]
        robots = [(row.robot_id, row.role, row.availability, row.assignment_id, row.assignment_generation,
                   row.safety_level, row.actuation_state, row.localization_state, row.load_state)
                  for row in snapshot.robots]
        inventory = message_to_ordereddict(snapshot.inventory)
        inventory.pop('meta', None)
        digest = json.dumps((sources, robots, [message_to_ordereddict(row) for row in snapshot.tasks],
                             inventory, [message_to_ordereddict(row) for row in snapshot.corridors],
                             snapshot.mode.mode, snapshot.mode.system_state, snapshot.missing_sources),
                            sort_keys=True, separators=(',', ':'))
        row = self.db.execute('SELECT id, digest FROM snapshots ORDER BY id DESC LIMIT 1').fetchone()
        if row and row[1] == digest:
            return row[0]
        identifier = (row[0] + 1) if row else 1
        with self.db:
            self.db.execute('INSERT INTO snapshots VALUES (?, ?)', (identifier, digest))
            self.db.execute('DELETE FROM snapshots WHERE id < ?', (identifier,))
        return identifier

    def publish(self):
        now = self.get_clock().now()
        if now.nanoseconds <= 0:
            return
        snapshot = FleetSnapshot()
        selected = []
        tasks = self.latest('tasks', now.nanoseconds)
        inventory = self.latest('inventory', now.nanoseconds)
        corridors = self.latest('corridors', now.nanoseconds)
        for name, message, field, member in (
                ('tasks', tasks, 'tasks', 'tasks'), ('inventory', inventory, 'inventory', None),
                ('corridors', corridors, 'corridors', 'corridors')):
            if message is None:
                snapshot.missing_sources.append(name)
            else:
                selected.append(message)
                setattr(snapshot, field, getattr(message, member) if member else message)
        normal = True
        assignment_ids = self.assignments()
        for robot in self.robots:
            arm = robot in ARM_ROBOTS
            record = RobotSummary(robot_id=robot, role='MANIPULATOR' if arm else 'TRANSPORTER',
                                  load_applicable=not arm)
            assigned = [task for task in snapshot.tasks if task.state in
                        (GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING) and robot in
                        (task.manipulator_robot_id, task.transporter_robot_id)]
            for kind, ttl, schema, status in (('safety', .5, 1, 'level'),
                                               ('actuation', .3, 2, 'state'),
                                               ('localization', 1., 1, 'state'),
                                               ('load', .5, 1, 'state')):
                if kind == 'load' and arm:
                    continue
                message = self.latest((robot, kind), now.nanoseconds, ttl, schema)
                if message is None or message.robot_id != robot:
                    if kind != 'load' or assigned:
                        snapshot.missing_sources.append(f'{robot}/{kind}')
                    continue
                selected.append(message)
                setattr(record, kind + '_meta', message.meta)
                suffix = '_level' if kind == 'safety' else '_state'
                setattr(record, kind + suffix, getattr(message, status))
                if kind == 'safety' and message.level >= SafetyState.STOP_REQUIRED:
                    normal = False
            if arm:
                candidates = self.latest((robot, 'candidates'), now.nanoseconds)
                if candidates is not None:
                    selected.append(candidates)
                    if candidates.robot_id == robot:
                        snapshot.candidate_sets.extend(candidates.candidate_sets)
            if len(assigned) == 1:
                record.availability = 'BUSY'
                record.assignment_generation = assigned[0].assignment_generation
                record.assignment_id = assignment_ids.get(
                    (assigned[0].task_id, record.assignment_generation, robot), '')
            snapshot.robots.append(record)

        snapshot.mode.mode = self.agent_mode
        snapshot.mode.system_state = (OperationMode.SYSTEM_NORMAL if normal and not snapshot.missing_sources
                                      else OperationMode.SYSTEM_UNKNOWN)
        snapshot.snapshot_id = self.get_id(snapshot, selected)
        meta = snapshot.meta
        meta.header.stamp = now.to_msg()
        meta.schema_version, meta.revision = 1, snapshot.snapshot_id
        meta.source_id, meta.source_session_id = 'd4_team_advisory', self.session
        meta.valid = True
        snapshot.mode.meta = meta
        self.current = snapshot
        self.current_at = time.monotonic()
        if self.waits is not None:
            cycles = self.waits.sync(corridors)
            if cycles != self.last_cycles:
                with self.db:
                    self.db.execute('INSERT INTO wait_cycles VALUES (?, ?, ?, ?)',
                                    (snapshot.snapshot_id, self.session, now.nanoseconds,
                                     json.dumps(cycles) if cycles is not None else None))
                self.last_cycles = cycles
        self.snapshot_pub.publish(snapshot)
        for robot, publisher in self.scoped.items():
            scoped = deepcopy(snapshot)
            scoped.robots = [record for record in snapshot.robots if record.robot_id == robot]
            scoped.tasks = [task for task in snapshot.tasks if robot in
                            (task.manipulator_robot_id, task.transporter_robot_id)]
            objects = {task.object_id for task in scoped.tasks}
            scoped.inventory.items = [item for item in scoped.inventory.items if item.object_id in objects]
            scoped.candidate_sets = [item for item in snapshot.candidate_sets
                                     if item.robot_id == robot and item.object_id in objects]
            scoped.holds = [hold for hold in snapshot.holds if robot in hold.scope_robot_ids]
            scoped.open_failures = []
            publisher.publish(scoped)
        self.receiver_pub.publish(AgentReceiveStateList(meta=meta, agents=[
            AgentReceiveState(sender_agent_id=agent, agent_receive_generation=self.generation,
                              state=(AgentReceiveState.RECOVERY_SHADOW if self.agent_mode == OperationMode.ADVISORY
                                     else AgentReceiveState.UNKNOWN))
            for agent in (AGENT, *('agent_' + robot for robot in self.robots))]))

    def assignments(self):
        if not self.task_db:
            return {}
        from contextlib import closing
        found = {}
        try:
            with closing(sqlite3.connect(self.task_db, uri=True, timeout=.1)) as db:
                for task_id, raw in db.execute('SELECT task_id, state_json FROM tasks'):
                    assignment = json.loads(raw).get('assignment')
                    if assignment:
                        for key in ('manipulator_robot_id', 'transporter_robot_id'):
                            found[task_id, assignment['assignment_generation'], assignment[key]] = (
                                assignment['assignment_id'])
        except (sqlite3.Error, ValueError, KeyError):
            return {}
        return found

    def on_proposal(self, robot, proposal):
        if (proposal.sender_agent_id != 'agent_' + robot or not proposal.proposal_id
                or not proposal.agent_session_id):
            return
        reason = 'MODE_RECORD_ONLY'
        snapshot = self.current
        manipulator = robot in ARM_ROBOTS
        allowed_action = AgentProposal.PREFER_CANDIDATE if manipulator else AgentProposal.NO_ACTION
        if proposal.schema_version != 1 or proposal.action != allowed_action:
            reason = 'SCHEMA_INVALID'
        elif self.agent_mode == OperationMode.OFF:
            reason = 'RECEIVER_NOT_ACTIVE'
        elif proposal.agent_receive_generation != self.generation:
            reason = 'STALE_GENERATION'
        elif not self.current_normal_snapshot(proposal.snapshot_id):
            reason = 'STALE_SNAPSHOT'
        else:
            task = next((task for task in snapshot.tasks if task.task_id == proposal.task_id), None)
            assignment = self.assignments().get((proposal.task_id, proposal.assignment_generation, robot))
            candidate = proposal.candidate
            matching_sets = [item for item in snapshot.candidate_sets
                             if item.robot_id == robot and item.object_id == proposal.object_id
                             and item.candidate_set_id == candidate.candidate_set_id
                             and item.scene_revision == candidate.scene_revision
                             and self.candidate_fresh(item)]
            assigned_robot = ((task.manipulator_robot_id if manipulator else task.transporter_robot_id)
                              if task is not None else '')
            if (proposal.target_robot_id != robot or not task or assigned_robot != robot
                    or task.object_id != proposal.object_id or task.team_id != proposal.team_id
                    or task.task_revision != proposal.task_revision or task.hold_ids or task.deferred
                    or task.state not in (GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)
                    or task.assignment_generation != proposal.assignment_generation
                    or not assignment or assignment != proposal.assignment_id):
                reason = 'TARGET_OUT_OF_SCOPE'
            elif not manipulator:
                summary = next((item for item in snapshot.robots if item.robot_id == robot), None)
                if summary is None or not self.transport_evidence_matches(summary, proposal.evidence_state_ids):
                    reason = 'EVIDENCE_MISMATCH'
            elif (candidate.proposal_id != proposal.proposal_id or len(matching_sets) != 1
                  or not any(item.candidate_id == candidate.candidate_id and item.reachable
                             and item.collision_free for item in matching_sets[0].candidates)):
                reason = 'EVIDENCE_MISMATCH'
            else:
                meta = matching_sets[0].meta
                evidence = f'state:{meta.source_id}:{meta.source_session_id}:{meta.revision}'
                if list(proposal.evidence_state_ids) != [evidence]:
                    reason = 'EVIDENCE_MISMATCH'
        decision = AgentDecision.RECORDED_ONLY if reason == 'MODE_RECORD_ONLY' else AgentDecision.REJECTED
        body = json.dumps(message_to_ordereddict(proposal), sort_keys=True)
        row = self.db.execute('SELECT body, decision, reason FROM proposals WHERE id=?',
                              (proposal.proposal_id,)).fetchone()
        if row:
            decision, reason = (row[1], row[2]) if row[0] == body else (
                AgentDecision.REJECTED, 'EVIDENCE_MISMATCH')
        else:
            with self.db:
                self.db.execute('INSERT INTO proposals VALUES (?, ?, ?, ?)',
                                (proposal.proposal_id, body, decision, reason))
        self.decision_pub.publish(AgentDecision(sender_agent_id=proposal.sender_agent_id,
                                              proposal_id=proposal.proposal_id,
                                              snapshot_id=proposal.snapshot_id,
                                              decision=decision, reason_code=reason))

    def transport_evidence_matches(self, summary, evidence):
        if (summary.role != 'TRANSPORTER' or not summary.load_applicable
                or summary.load_state not in (LoadState.EMPTY, LoadState.STOWED)
                or summary.localization_state != LocalizationHealth.OK):
            return False
        sources = (summary.load_meta, summary.localization_meta)
        return (all(self.meta_fresh(meta) for meta in sources)
                and list(evidence) == [f'state:{meta.source_id}:{meta.source_session_id}:{meta.revision}'
                                       for meta in sources])

    def meta_fresh(self, meta):
        stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
        return (meta.valid and meta.schema_version == 1 and meta.revision > 0 and stamp > 0
                and 0 <= self.get_clock().now().nanoseconds - stamp < 1_000_000_000)

    def candidate_fresh(self, item):
        return self.meta_fresh(item.meta)

    def current_normal_snapshot(self, snapshot_id):
        snapshot = self.current
        return (snapshot is not None and snapshot.snapshot_id == snapshot_id
                and snapshot.mode.system_state == OperationMode.SYSTEM_NORMAL
                and time.monotonic() - self.current_at < 1.5
                and self.candidate_fresh(snapshot))

    def on_plan(self, plan):
        snapshot = self.current
        if plan.sender_agent_id != AGENT or not plan.plan_id or not plan.agent_session_id:
            return
        reason = 'MODE_RECORD_ONLY'
        if plan.schema_version != 1 or plan.plan_revision != 1:
            reason = 'SCHEMA_INVALID'
        elif self.agent_mode == OperationMode.OFF:
            reason = 'RECEIVER_NOT_ACTIVE'
        elif plan.team_id != self.team_id:
            reason = 'TARGET_OUT_OF_SCOPE'
        elif plan.agent_receive_generation != self.generation:
            reason = 'STALE_GENERATION'
        elif not self.current_normal_snapshot(plan.snapshot_id):
            reason = 'STALE_SNAPSHOT'
        else:
            context = dict(snapshot_id=snapshot.snapshot_id, usable=True, team_id=plan.team_id,
                           tasks={
                               task.task_id: {'object_id': task.object_id, 'assignment': {
                                   'MANIPULATOR': task.manipulator_robot_id, 'TRANSPORTER': task.transporter_robot_id}}
                               for task in snapshot.tasks if task.team_id == self.team_id and task.state in
                               (GroupTaskStatus.QUEUED, GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)
                               and not task.hold_ids and not task.deferred},
                           locations={loc.location_id: loc.purpose for loc in snapshot.inventory.locations
                                      if loc.state not in (loc.UNKNOWN, loc.INACTIVE)},
                           robot_roles={robot.robot_id: robot.role for robot in snapshot.robots},
                           predicates=self.predicates)
            try:
                validate_draft(dict(decision='PLAN', snapshot_id=plan.snapshot_id, team_id=plan.team_id,
                                    task_ids=list(plan.task_ids), explanation=plan.explanation,
                                    steps=[message_to_ordereddict(step) for step in plan.steps]), context)
            except (ValueError, ValidationError):
                reason = 'EVIDENCE_MISMATCH'
        decision = AgentDecision.RECORDED_ONLY if reason == 'MODE_RECORD_ONLY' else AgentDecision.REJECTED
        body = json.dumps(message_to_ordereddict(plan), sort_keys=True)
        old = self.db.execute('SELECT body, decision, reason FROM plans WHERE id=?', (plan.plan_id,)).fetchone()
        if old:
            decision, reason = (old[1], old[2]) if old[0] == body else (
                AgentDecision.REJECTED, 'EVIDENCE_MISMATCH')
        else:
            with self.db:
                self.db.execute('INSERT INTO plans VALUES (?, ?, ?, ?)', (plan.plan_id, body, decision, reason))
        self.decision_pub.publish(AgentDecision(sender_agent_id=AGENT, plan_id=plan.plan_id,
                                              plan_revision=plan.plan_revision, snapshot_id=plan.snapshot_id,
                                              decision=decision, reason_code=reason))


def main():
    rclpy.init()
    node = None
    try:
        node = AdvisoryFleet()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.db.close()
            node.destroy_node()
        rclpy.try_shutdown()
