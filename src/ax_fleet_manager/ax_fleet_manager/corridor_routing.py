"""Prepare the guarded part of a D2 navigation before its final D1 goal."""
import math
from pathlib import Path

from ax_corridor_manager.crossing import CorridorCrossing
from ax_corridor_manager.manager import boottime
from ax_corridor_manager.node import recent_robot_x
from ax_corridor_manager.policy import load_policy
from ax_environment.regions import parse_regions
from tf2_ros import Buffer, TransformListener

from .ports import PortError


class CorridorRouter:
    """Use the same approved lane rules and map geometry as the D3 grant server."""

    def __init__(self, node, regions_file, policy_file, task_topic, map_revision):
        """Check the approved policy and bind the shared fleet TF listener."""
        data = Path(regions_file).read_bytes()
        self.regions = parse_regions(data.decode('utf-8'))
        if self.regions['map_revision'] != map_revision or map_revision != 3:
            raise ValueError('D2 corridor routing requires warehouse map revision 3')
        _, rules, self.emergency_destinations = load_policy(
            policy_file, data, self.regions, use_sim_time=node.get_parameter('use_sim_time').value,
            task_topic=task_topic,
        )
        if len(rules) != 3 or set(rules.values()) != {'west', 'east', 'emergency'}:
            raise ValueError('D2 requires an approved policy with three distinct lane rules')
        self.by_entrance = {rule: corridor for corridor, rule in rules.items()}
        self.bounds = {
            row['id']: row['bounds'] for row in self.regions['regions'] if row['id'] in rules
        }
        exits = {(bounds[0], bounds[2]) for bounds in self.bounds.values()}
        if len(exits) != 1:
            raise ValueError('D2 requires shared west and east warehouse boundaries')
        self.west, self.east = exits.pop()
        self.node = node
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def robot_x(self, robot):
        """Read a fresh map position for route selection."""
        return recent_robot_x(self.buffer, robot, self.node.get_clock().now().nanoseconds)

    def select(self, origin_x, target_x, target_id):
        """Select by crossing direction or by a registered emergency destination."""
        sides = [self._side(x) for x in (origin_x, target_x)]
        if None in sides:
            raise PortError('D3_ROUTE_SIDE_UNAVAILABLE', uncertain=False)
        entry, exit_side = sides
        if entry == exit_side:
            return None
        rule = 'emergency' if target_id in self.emergency_destinations else entry
        return self.by_entrance[rule], entry

    def _side(self, x):
        if x is None or not math.isfinite(x) or self.west <= x <= self.east:
            return None
        return 'west' if x < self.west else 'east'

    def prepare(self, navigation, intent, pose):
        """Build a passage only for a goal across the warehouse boundary."""
        choice = self.select(self.robot_x(navigation.robot), pose['x'], intent.args['location_id'])
        if choice is None:
            return None
        corridor, side = choice
        return RoutePreparation(self.node, navigation, self.regions, self.bounds[corridor],
                                corridor, side, intent.execution, self.buffer)

    def close(self):
        """Detach the fleet pose listener."""
        self.listener.unregister()


class RoutePreparation:
    """Approach, stop, cross under D3 authority and leave the final goal to D2."""

    def __init__(self, node, navigation, regions, bounds, corridor, side, execution, tf_buffer):
        """Bind independent D1 approach and crossing legs to one D2 assignment."""
        self.navigation = navigation
        self.assignment = {key: execution[key]
                           for key in ('assignment_id', 'assignment_generation')}
        self.approach_id = execution['execution_id'] + ':d3-approach'
        self.crossing = CorridorCrossing(
            node, navigation, regions, corridor, side,
            execution_id=execution['execution_id'] + ':d3-crossing',
            **self.assignment, timeout_s=360.0, tf_buffer=tf_buffer,
        )
        west, south, east, north = bounds
        x, yaw = (west - 1.8, 0.0) if side == 'west' else (east + 1.8, math.pi)
        self.approach = {'x': x, 'y': (south + north) / 2, 'yaw': yaw}
        self.deadline = boottime() + 130.0
        self.phase = 'approaching'
        self.failure = ''
        self.approach_sent = False
        self.staging_stop = False
        self.interrupted = False

    def abort(self, reason):
        """Stop the preparation without sending the final destination goal."""
        if self.phase not in ('ready', 'failed') and not self.interrupted:
            self.interrupted = True
            self.failure = reason
            self.crossing.abort(reason)

    def advance(self):
        """Advance on the LiveDevNode executor without blocking callbacks."""
        if self.phase == 'approaching':
            if boottime() >= self.deadline and not self.interrupted:
                self.abort('D3_APPROACH_TIMEOUT')
            self._advance_approach()
        if self.phase == 'crossing':
            progress = self.crossing.advance()
            if progress == 'released':
                self.phase = 'ready'
            elif progress == 'failed':
                self.failure = self.crossing.failure
                self.phase = 'failed'
        return self.phase

    def _advance_approach(self):
        at_entrance = self.crossing.approach_observed()
        if not self.approach_sent:
            if self.interrupted:
                self.phase = 'failed'
            elif at_entrance:
                self.phase = 'crossing'
            else:
                self.approach_sent = True
                try:
                    self.navigation.submit(execution_id=self.approach_id, **self.assignment,
                                           staging_for=self.crossing.execution_id, **self.approach)
                except (RuntimeError, ValueError) as error:
                    self.failure = f'D3_APPROACH_SUBMIT:{error}'
                    self.phase = 'failed'
            return

        row = self.navigation.get_execution(self.approach_id)
        state = row['state'] if row else 'UNKNOWN'
        if state == 'ACTIVE' and (at_entrance or self.interrupted):
            self.staging_stop = at_entrance
            self.navigation.cancel(self.approach_id)
        if state not in self.crossing.TERMINAL_NAV:
            return
        if state not in ('ARRIVED', 'CANCELED') or (state == 'CANCELED' and not self.staging_stop):
            self.failure = self.failure or f'D3_APPROACH_{state}'
            self.phase = 'failed'
            return
        if not self.navigation.recovery_status(self.approach_id)['stopped_after_terminal']:
            return
        if self.interrupted or not at_entrance:
            self.failure = self.failure or 'D3_ENTRANCE_NOT_CONFIRMED'
            self.phase = 'failed'
        else:
            if state == 'CANCELED':
                self.crossing.staged_after_cancel(self.approach_id)
            self.phase = 'crossing'

    def close(self):
        """Dispose of this preparation's observation streams."""
        self.crossing.close()
