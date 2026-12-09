"""Fit a diagnostic-only B2 Isolation Forest from existing localization records."""

import argparse
import json
import math
from pathlib import Path
import re


FEATURES = ('position_std_m', 'yaw_std_rad', 'amcl_age_s')


def samples(paths, map_id, limit):
    records = []
    seen = set()
    for path in paths:
        with path.open(encoding='utf-8') as stream:
            for line in stream:
                row = json.loads(line)
                if (row.get('kind') != 'tick' or row.get('state') != 'OK' or row.get('valid') is not True
                        or row.get('clock_valid') is not True or row.get('map_id') != map_id
                        or row.get('tf_chain_ok') is not True or row.get('reinit_active') is True):
                    continue
                values = [row.get(key) for key in ('position_std_m', 'yaw_std_rad', 'sim', 'amcl_stamp')]
                if any(type(value) not in (float, int) or not math.isfinite(value) for value in values):
                    continue
                pos_std, yaw_std, now, observation = values
                if min(pos_std, yaw_std) < 0 or not 0 < observation <= now:
                    continue
                ident = row.get('session'), observation
                if ident in seen:
                    continue
                seen.add(ident)
                records.append((pos_std, yaw_std, now - observation))
                if len(records) >= limit:
                    return records
    return records


def fit_forest(records, schema, features, **metadata):
    from sklearn.ensemble import IsolationForest

    if len(records) < 64:
        raise ValueError('At least 64 distinct reviewed diagnostic observations are required')
    model = IsolationForest(n_estimators=32, max_samples=min(len(records), 128),
                            random_state=42, n_jobs=1).fit(records)
    trees = []
    for estimator, feature_map in zip(model.estimators_, model.estimators_features_):
        tree = estimator.tree_
        trees.append([
            [int(left), int(right), int(feature_map[feature]) if feature >= 0 else -1,
             float(threshold), int(count)]
            for left, right, feature, threshold, count in
            zip(tree.children_left, tree.children_right, tree.feature, tree.threshold, tree.n_node_samples)
        ])
    return {'schema': schema, 'diagnostic_only': True, 'features': list(features),
            'training_rows': len(records), 'max_samples': int(model.max_samples_), 'trees': trees, **metadata}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('records', type=Path, nargs='+')
    parser.add_argument('--map-id', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--limit', type=int, default=50_000)
    args = parser.parse_args()
    if not re.fullmatch(r'[a-f0-9]{16}', args.map_id) or args.limit < 64:
        parser.error('Supply the B2 map ID and a sample cap of at least 64')
    artifact = fit_forest(samples(args.records, args.map_id, args.limit),
                          'b2-isolation-forest-v1', FEATURES, map_id=args.map_id)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(artifact, stream, separators=(',', ':'), allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
