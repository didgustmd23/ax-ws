"""Read and score numeric Isolation Forest artifacts without loading executable objects."""

import json
import math
from pathlib import Path


def expected_depth(samples):
    if samples <= 1:
        return 0.
    if samples == 2:
        return 1.
    return 2. * (math.log(samples - 1) + .5772156649015329) - 2. * (samples - 1) / samples


class DiagnosticForest:
    def __init__(self, filename, schema, features):
        with Path(filename).open('rb') as stream:
            raw = stream.read(2 * 1024 * 1024 + 1)
        if len(raw) > 2 * 1024 * 1024:
            raise ValueError('diagnostic model exceeds 2 MiB')
        artifact = json.loads(raw)
        max_samples = artifact.get('max_samples')
        if (artifact.get('schema') != schema or artifact.get('features') != list(features)
                or artifact.get('diagnostic_only') is not True
                or type(max_samples) is not int or not 2 <= max_samples <= 4096):
            raise ValueError('Invalid diagnostic model schema or feature order')
        self.artifact = artifact
        self.count = len(features)
        self.scale = expected_depth(max_samples)
        trees = artifact['trees']
        if not isinstance(trees, list) or not 1 <= len(trees) <= 256:
            raise ValueError('Invalid diagnostic tree count')
        self.trees = tuple(self._tree(tree, max_samples, self.count) for tree in trees)

    @staticmethod
    def _tree(tree, max_samples, count):
        if not isinstance(tree, list) or not 1 <= len(tree) <= 8192:
            raise ValueError('Invalid diagnostic tree size')
        child_ids = set()
        for index, node in enumerate(tree):
            if not isinstance(node, list) or len(node) != 5:
                raise ValueError('Invalid diagnostic node')
            left, right, feature, threshold, samples = node
            if (any(type(value) is not int for value in (left, right, feature, samples))
                    or not 1 <= samples <= max_samples
                    or type(threshold) not in (int, float) or not math.isfinite(threshold)):
                raise ValueError('Invalid diagnostic split')
            if left == right == -1:
                continue
            if (not 0 <= feature < count or left == right
                    or not index < left < len(tree) or not index < right < len(tree)
                    or left in child_ids or right in child_ids):
                raise ValueError('Invalid or cyclic diagnostic tree')
            child_ids.update((left, right))
        if len(child_ids) != len(tree) - 1:
            raise ValueError('Unreachable diagnostic tree nodes')
        return tuple(map(tuple, tree))

    def score(self, values):
        if len(values) != self.count or any(not math.isfinite(value) or value < 0 for value in values):
            return None
        depths = []
        for tree in self.trees:
            index, depth = 0, 0
            while True:
                left, right, feature, threshold, samples = tree[index]
                if left == -1:
                    depths.append(depth + expected_depth(samples))
                    break
                index = left if values[feature] <= threshold else right
                depth += 1
        return 2. ** (-math.fsum(depths) / (len(depths) * self.scale))
