"""Optional XGBoost ranking for candidates which already passed C3 checks."""

import json
import math
from pathlib import Path

FEATURES = (
    'width_m',
    'depth_m',
    'mass_kg',
    'confidence',
    'flatness_error_m',
    'center_offset_m',
    'approach_m',
    'retreat_m',
    'rule_score',
)


def feature_vector(surface, candidate):
    return (
        surface.width_m,
        surface.depth_m,
        surface.mass_kg,
        surface.confidence,
        surface.flatness_error_m,
        math.dist(surface.center, candidate.target.position),
        math.dist(candidate.approach.position, candidate.target.position),
        math.dist(candidate.retreat.position, candidate.target.position),
        candidate.rule_score,
    )


class CandidateRanker:
    def __init__(self, directory):
        import numpy as np
        from xgboost import XGBClassifier, __version__

        directory = Path(directory)
        data = json.loads((directory / 'meta.json').read_text(encoding='utf-8'))
        version = data.get('xgboost_version')
        if (
            data.get('schema') != 'c3-ranking-v1'
            or data.get('features') != list(FEATURES)
            or data.get('origin') != 'live_verified'
            or data.get('adopted') is not True
            or not isinstance(version, str)
            or version.split('.')[0] != __version__.split('.')[0]
        ):
            raise ValueError(
                'C3 ranking artifact is not adopted for these features and XGBoost version'
            )
        self.model = XGBClassifier(n_jobs=1)
        self.model.load_model(str(directory / 'model.json'))
        self.model.get_booster().set_param({'nthread': 1})
        self.as_array = np.asarray

    def __call__(self, surface, candidates):
        vectors = [feature_vector(surface, candidate) for candidate in candidates]
        if any(not all(math.isfinite(value) for value in row) for row in vectors):
            return None
        probabilities = self.model.predict_proba(self.as_array(vectors))
        if probabilities.shape != (len(candidates), 2):
            return None
        return [float(row[1]) for row in probabilities]
