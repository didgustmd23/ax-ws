"""Publish robot-scoped manipulation and transport opinions for development review."""

import time
from uuid import uuid4

from ax_interfaces.msg import AgentProposal, AgentReceiveState, AgentReceiveStateList
from ax_interfaces.msg import CandidatePreference, FleetSnapshot, GroupTaskStatus, LoadState
from ax_interfaces.msg import LocalizationHealth, OperationMode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .central_planner import EVENT, STATE, fresh


ROOT = '/ax/dev/team_sim/agent'


class RobotAdvisory(Node):
    def __init__(self):
        super().__init__('robot_advisory')
        self.robot = self.declare_parameter('robot_id', '').value
        if self.robot not in ('robot_1', 'robot_2', 'robot_3', 'robot_4'):
            raise ValueError('The team advisory requires a configured robot')
        self.manipulator = self.robot in ('robot_1', 'robot_3')
        self.agent = 'agent_' + self.robot
        self.session = uuid4().hex
        self.receivers = None
        self.last = 0
        self.last_transport_opinion = None
        self.publisher = self.create_publisher(AgentProposal, ROOT + '/' + self.agent + '/proposal', EVENT)
        self.create_subscription(AgentReceiveStateList, ROOT + '/receive_state', self.receive, STATE)
        self.create_subscription(FleetSnapshot, ROOT + '/' + self.robot + '/snapshot', self.consider, STATE)

    def receive(self, message):
        self.receivers = (message, time.monotonic())

    def consider(self, snapshot):
        now = self.get_clock().now().nanoseconds
        if (not self.receivers or snapshot.snapshot_id <= self.last or not fresh(snapshot.meta, now)
                or not fresh(snapshot.mode.meta, now) or snapshot.mode.mode != OperationMode.ADVISORY
                or snapshot.mode.system_state != OperationMode.SYSTEM_NORMAL or snapshot.mode.restoring):
            return
        listing, received = self.receivers
        if not fresh(listing.meta, now) or time.monotonic() - received >= 3.:
            return
        receivers = [row for row in listing.agents if row.sender_agent_id == self.agent
                     and row.state in (AgentReceiveState.ACTIVE, AgentReceiveState.RECOVERY_SHADOW)]
        robots = [row for row in snapshot.robots if row.robot_id == self.robot]
        tasks = [row for row in snapshot.tasks
                 if (row.manipulator_robot_id if self.manipulator else row.transporter_robot_id) == self.robot
                 and row.state in (GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)
                 and not row.hold_ids and not row.deferred]
        if len(receivers) != 1 or len(robots) != 1 or len(tasks) != 1:
            return
        robot, task, receiver = robots[0], tasks[0], receivers[0]
        if (not robot.assignment_id or not receiver.agent_receive_generation
                or task.assignment_generation != robot.assignment_generation):
            return
        common = dict(sender_agent_id=self.agent, agent_session_id=self.session,
                      agent_receive_generation=receiver.agent_receive_generation, schema_version=1,
                      team_id=task.team_id, target_robot_id=self.robot, task_id=task.task_id,
                      task_revision=task.task_revision, snapshot_id=snapshot.snapshot_id,
                      assignment_id=robot.assignment_id, assignment_generation=robot.assignment_generation,
                      object_id=task.object_id)
        if not self.manipulator:
            key = (receiver.agent_receive_generation, robot.assignment_id, robot.assignment_generation,
                   task.task_revision, robot.load_state)
            if (key == self.last_transport_opinion or not robot.load_applicable
                    or robot.role != 'TRANSPORTER' or robot.localization_state != LocalizationHealth.OK
                    or robot.load_state not in (LoadState.EMPTY, LoadState.STOWED)
                    or not all(fresh(meta, now) and now - (meta.header.stamp.sec * 10**9
                                                          + meta.header.stamp.nanosec) < 10**9
                               for meta in (robot.load_meta, robot.localization_meta))):
                return
            self.last, self.last_transport_opinion = snapshot.snapshot_id, key
            self.publisher.publish(AgentProposal(
                **common, proposal_id='proposal-' + str(uuid4()), action=AgentProposal.NO_ACTION,
                evidence_state_ids=[f'state:{meta.source_id}:{meta.source_session_id}:{meta.revision}'
                                    for meta in (robot.load_meta, robot.localization_meta)],
                explanation='Transporter has a known cargo state and fresh localization for this assignment',
            ))
            return
        candidates = [group for group in snapshot.candidate_sets
                      if group.robot_id == self.robot and group.object_id == task.object_id
                      and group.scene_revision and group.candidate_set_id and fresh(group.meta, now)
                      and now - (group.meta.header.stamp.sec * 10**9
                                 + group.meta.header.stamp.nanosec) < 10**9]
        if len(candidates) != 1:
            return
        group = candidates[0]
        usable = {row.candidate_id for row in group.candidates if row.reachable and row.collision_free}
        preferred = next((key for key in group.default_ranking if key in usable), None)
        if not preferred:
            return
        self.last = snapshot.snapshot_id
        identifier = 'proposal-' + str(uuid4())
        meta = group.meta
        self.publisher.publish(AgentProposal(
            **common, proposal_id=identifier, action=AgentProposal.PREFER_CANDIDATE,
            evidence_state_ids=[f'state:{meta.source_id}:{meta.source_session_id}:{meta.revision}'],
            candidate=CandidatePreference(proposal_id=identifier, candidate_set_id=group.candidate_set_id,
                                          candidate_id=preferred, scene_revision=group.scene_revision),
            explanation='Highest ranked reachable and collision-free candidate in the scoped snapshot',
        ))


def main():
    rclpy.init()
    node = None
    try:
        node = RobotAdvisory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
