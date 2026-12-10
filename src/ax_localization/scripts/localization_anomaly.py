"""Load the map-scoped B2 diagnostic forest."""

import re

from ax_travel_time_ml.diagnostic_forest import DiagnosticForest as NumericForest


FEATURES = ('position_std_m', 'yaw_std_rad', 'amcl_age_s')


class DiagnosticForest(NumericForest):
    def __init__(self, filename):
        super().__init__(filename, 'b2-isolation-forest-v1', FEATURES)
        self.map_id = self.artifact.get('map_id')
        if not isinstance(self.map_id, str) or not re.fullmatch(r'[a-f0-9]{16}', self.map_id):
            raise ValueError('B2 diagnostic model requires a recorded map ID')
