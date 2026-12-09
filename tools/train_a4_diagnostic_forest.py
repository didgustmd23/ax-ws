"""Fit a diagnostic-only A4 Isolation Forest from reviewed control recordings."""

import argparse
import json
import math
from pathlib import Path

from train_b2_diagnostic_forest import fit_forest


FEATURES = ('linear_speed', 'angular_speed', 'max_joint_speed')


def read_normal(paths, robot):
    rows = []
    seen = set()
    for path in paths:
        with path.open(encoding='utf-8') as stream:
            for line in stream:
                raw = json.loads(line)
                if raw.get('robot_id') != robot or raw.get('valid') is not True or raw.get('state') not in (1, 4):
                    continue
                key = raw.get('session'), raw.get('stamp_ns')
                if (not isinstance(key[0], str) or not key[0] or type(key[1]) is not int
                        or key[1] <= 0 or key in seen):
                    continue
                values = [raw.get(name) for name in FEATURES]
                if any(type(value) not in (float, int) or not math.isfinite(value) or value < 0 for value in values):
                    continue
                rows.append(tuple(values))
                seen.add(key)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('normal_capture', type=Path, nargs='+',
                        help='Already reviewed, normal A4 control diagnostic JSONL captures')
    parser.add_argument('--robot', required=True, choices=('robot_1', 'robot_2', 'robot_3', 'robot_4'))
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    observed = read_normal(args.normal_capture, args.robot)
    artifact = fit_forest(observed, 'a4-isolation-forest-v1', FEATURES, robot_id=args.robot)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(artifact, stream, separators=(',', ':'), allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
