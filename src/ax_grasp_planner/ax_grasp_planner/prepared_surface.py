"""Load Gazebo-only target association and path checks for an exact C2 observation."""

from dataclasses import fields
import json
import math
from pathlib import Path

from .c2_message_input import C2MessageContext
from .planner import Constraints


class PreparedSurface:
    def __init__(self, directory, associate=None, *, offer_drafts=False, draft_provider=None):
        from c2_surface_adapter import AdapterInputs, Sourced, TargetAssociation

        self.inputs_type = AdapterInputs
        self.sourced_type = Sourced
        self.association_type = TargetAssociation
        self.associate = associate
        self.offer_drafts = offer_drafts
        self.draft_provider = draft_provider
        self.directory = Path(directory).resolve(strict=True)
        if not self.directory.is_dir():
            raise ValueError('C3 evidence path must be a directory')

    def __call__(self, message):
        identifier = message.observation_id
        if not identifier.startswith('obs-') or not all(
            c.isascii() and (c.isalnum() or c == '-') for c in identifier
        ):
            return None
        automatic_draft = False
        try:
            with (self.directory / f'{identifier}.json').open('rb') as stream:
                raw = stream.read(64 * 1024 + 1)
        except FileNotFoundError:
            if not self.offer_drafts or self.draft_provider is None:
                return None
            evidence = self.draft_provider(message)
            if evidence is None:
                return None
            automatic_draft = True
        else:
            if len(raw) > 64 * 1024:
                raise ValueError('C3 evidence file exceeds 64 KiB')
            evidence = json.loads(raw)
        if (
            evidence.get('simulation_only') is not True
            or evidence.get('source_id') != message.meta.source_id
            or evidence.get('source_session_id') != message.meta.source_session_id
            or evidence.get('revision') != message.meta.revision
        ):
            return None
        metadata = evidence['metadata']
        association_record = evidence.get('association')
        if self.associate is not None:
            if not automatic_draft:
                association_record = self.associate(message)
            if (
                association_record is None
                or association_record['object_id'] != metadata['object_id']['value']
            ):
                return None
            metadata = {
                **metadata,
                'normal_outward': {'value': True, 'source': association_record['evidence_ref']},
                'confidence': {'value': message.score, 'source': 'c1_detection'},
            }
        if not isinstance(association_record, dict):
            return None
        association = self.association_type(**association_record)
        inputs = self.inputs_type(
            **{
                item.name: self.sourced_type(**metadata[item.name])
                for item in fields(self.inputs_type)
                if item.name != 'target_association'
            },
            target_association=association,
        )
        frame = evidence['frame']
        if frame not in ('observed', 'transformed'):
            raise ValueError('Unknown C2 geometry selection')
        if self.associate is not None and frame != 'transformed':
            return None
        geometry = getattr(message, frame)
        if len(geometry) != 1 or geometry[0].frame_id != evidence['path_frame_id']:
            return None
        paths = evidence.get('checked_paths')
        if paths is None and self.offer_drafts:
            return C2MessageContext(
                inputs, Constraints(**evidence['constraints']), frame=frame, draft=True
            )
        if (
            not isinstance(paths, list)
            or not 1 <= len(paths) <= 32
            or any(
                not isinstance(path.get('evidence_ref'), str) or not path['evidence_ref'].strip()
                for path in paths
            )
        ):
            raise ValueError('C3 requires path evidence references')
        checked = tuple(
            tuple(self._pose(path[name]) for name in ('approach', 'target', 'retreat'))
            for path in paths
            if path.get('reachable') is True and path.get('collision_free') is True
        )

        def reachable(pose):
            return any(self._matches(pose, recorded) for path in checked for recorded in path)

        def collision_free(*poses):
            return any(
                all(self._matches(pose, recorded) for pose, recorded in zip(poses, path))
                for path in checked
            )

        return C2MessageContext(
            inputs, Constraints(**evidence['constraints']), reachable, collision_free, frame=frame
        )

    @staticmethod
    def _pose(data):
        position, orientation = data['position'], data['orientation']
        if (
            len(position) != 3
            or len(orientation) != 4
            or not all(
                type(value) in (int, float) and math.isfinite(value)
                for value in (*position, *orientation)
            )
            or not math.isclose(math.hypot(*orientation), 1.0, abs_tol=1e-6)
        ):
            raise ValueError('Invalid pose in C3 path evidence')
        return position, orientation

    @staticmethod
    def _matches(pose, recorded):
        position, orientation = recorded
        return (
            math.dist(pose.position, position) <= 1e-6
            and min(
                math.dist(pose.orientation, orientation),
                math.dist(pose.orientation, [-value for value in orientation]),
            )
            <= 1e-6
        )
