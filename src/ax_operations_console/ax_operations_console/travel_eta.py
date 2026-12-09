"""Read-only estimates for active D2 navigation legs in the development console."""

from contextlib import closing
import json
import math
from pathlib import Path
import sqlite3
from threading import Event, Lock, Thread


class TravelEta:
    def __init__(self, store, model_dir, catalog_file, task_ids, sim_clock, log_error):
        from ax_fleet_manager import group_model as gm
        from ax_fleet_manager.task_store import eta_sample, state_from_dict
        from ax_travel_time_ml.features import LocationCatalog
        from ax_travel_time_ml.predict import EtaPredictor

        self.uri = Path(store).resolve(strict=True).as_uri() + '?mode=ro'
        self.model = EtaPredictor(model_dir, catalog=LocationCatalog.load(catalog_file))
        self.running, self.states = gm.TASK_RUNNING, state_from_dict
        self.sample = eta_sample
        self.task_ids, self.sim_clock, self.log_error = task_ids, sim_clock, log_error
        self.lock = Lock()
        self.value = {}
        self.stop = Event()
        self.worker = Thread(target=self.refresh, name='console_eta', daemon=True)
        self.worker.start()

    def refresh(self):
        last_error = None
        while not self.stop.is_set():
            try:
                ids = tuple(dict.fromkeys(self.task_ids()))[:64]
                result = self.read(ids) if ids else {}
                last_error = None
            except (sqlite3.Error, KeyError, ValueError, TypeError, OSError, RuntimeError) as error:
                result = {}
                if str(error) != last_error:
                    last_error = str(error)
                    self.log_error(f'ETA unavailable: {last_error}')
            with self.lock:
                self.value = result
            self.stop.wait(1.)

    def read(self, task_ids):
        now = self.sim_clock()
        if not math.isfinite(now) or now <= 0:
            return {}
        marks = ','.join('?' for _ in task_ids)
        result = {}
        with closing(sqlite3.connect(self.uri, uri=True, timeout=.15)) as db:
            db.execute('BEGIN')
            rows = db.execute(f'SELECT state_json FROM tasks WHERE task_id IN ({marks})', task_ids)
            for (raw,) in rows:
                state = self.states(json.loads(raw))
                if (state.task_state != self.running or state.assignment is None
                        or state.inhibit or state.hold_ids or state.cancel_requested):
                    continue
                legs = []
                for step in state.spec.steps:
                    run = state.steps[step.step_key]
                    if step.operation != 'NAVIGATE_TO' or run.status not in ('SENT', 'ACCEPTED'):
                        continue
                    row = self.sample(state, step, run)
                    sent = row['sent_sim_s']
                    if sent is None or sent <= 0 or sent > now:
                        continue
                    previous = db.execute(
                        'SELECT duration_sim_s FROM eta_samples WHERE task_id=? AND robot_id=? '
                        "AND status='SUCCEEDED' AND provenance='LIVE' AND finished_sim_s <= ? "
                        'AND duration_sim_s > 0 ORDER BY finished_sim_s DESC LIMIT 1',
                        (state.spec.task_id, row['robot_id'], sent)).fetchone()
                    eta = self.model.predict(row, prev_nav_duration_s=previous[0] if previous else None)
                    if eta.eta_s is None or not math.isfinite(eta.eta_s):
                        continue
                    legs.append({'robot_id': row['robot_id'], 'step': step.step_key, 'sim_s': eta.eta_s,
                                 'elapsed_sim_s': now - sent, 'source': eta.source, 'reasons': eta.reasons})
                if legs:
                    result[state.spec.task_id] = {'task_revision': state.spec.task_revision,
                                                  'assignment_generation': state.assignment.assignment_generation,
                                                  'legs': legs}
        return result

    def snapshot(self):
        with self.lock:
            return self.value.copy()

    def close(self):
        self.stop.set()
        self.worker.join(timeout=1.)
