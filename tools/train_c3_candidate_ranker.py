"""Fit and compare a C3 ranking model using independently observed candidate outcomes."""

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path

from ax_grasp_planner.ranking import FEATURES


def read_rows(path):
    rows = []
    seen = set()
    with path.open(encoding='utf-8', newline='') as stream:
        for raw in csv.DictReader(stream):
            if raw['provenance'] != 'LIVE_VERIFIED' or raw['outcome'] not in ('SUCCEEDED', 'FAILED'):
                continue
            key = raw['scene_id'], raw['candidate_id']
            if not all(key) or key in seen:
                raise ValueError('Each verified scene/candidate outcome must occur once')
            seen.add(key)
            vector = [float(raw[name]) for name in FEATURES]
            if not all(math.isfinite(value) for value in vector):
                raise ValueError(f'Nonfinite verified feature for {key}')
            rows.append((key, vector, int(raw['outcome'] == 'SUCCEEDED')))
    return rows


def compare(rows, probabilities):
    scenes = defaultdict(list)
    for ((scene, candidate), vector, outcome), probability in zip(rows, probabilities):
        scenes[scene].append((candidate, vector[-1], outcome, float(probability)))
    baseline = model = compared = 0
    for candidates in scenes.values():
        if len(candidates) < 2:
            continue
        baseline += min(candidates, key=lambda item: (-item[1], item[0]))[2]
        model += min(candidates, key=lambda item: (-item[3], -item[1], item[0]))[2]
        compared += 1
    return {'verified_scenes': compared, 'rule_top_successes': baseline, 'model_top_successes': model}


def train(training, validation, directory):
    import numpy as np
    from xgboost import XGBClassifier, __version__

    seen_training = {scene for (scene, _), _, _ in training}
    seen_validation = {scene for (scene, _), _, _ in validation}
    if (len(training) < 64 or seen_training & seen_validation or not validation
            or {row[2] for row in training} != {0, 1}):
        raise ValueError('Training needs both outcomes, at least 64 rows and disjoint held-out scenes')
    model = XGBClassifier(n_estimators=80, max_depth=3, learning_rate=.08, random_state=42,
                          n_jobs=1, eval_metric='logloss')
    model.fit(np.asarray([row[1] for row in training]), np.asarray([row[2] for row in training]))
    probabilities = model.predict_proba(np.asarray([row[1] for row in validation]))[:, 1]
    report = compare(validation, probabilities)
    # Single-trial scenes do not reveal which of their competing candidates would work.
    adopted = report['verified_scenes'] >= 10 and report['model_top_successes'] > report['rule_top_successes']
    directory.mkdir(parents=True)
    model.save_model(str(directory / 'model.json'))
    (directory / 'meta.json').write_text(json.dumps({
        'schema': 'c3-ranking-v1', 'features': list(FEATURES), 'origin': 'live_verified',
        'adopted': adopted, 'xgboost_version': __version__,
        'training_rows': len(training), 'validation_rows': len(validation), 'comparison': report,
    }, indent=2) + '\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('training', type=Path)
    parser.add_argument('validation', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    train(read_rows(args.training), read_rows(args.validation), args.output)


if __name__ == '__main__':
    main()
