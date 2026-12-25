"""Collect task-start ETA predictions and compare them with completed attempts."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import select
import subprocess
import time


TRAFFIC_WINDOW_S = 10.0
MAX_PENDING_PREDICTIONS = 8
FEATURE_VERSION = 'final_v1_live_proxy_1'


def zone(y):
    return 'South' if y < -5.0 else 'North' if y > 5.0 else 'Central'


def build_features(pickup, dropoff, robot_id, fleet_size, traffic):
    """Use the exporter geometry fallback and traffic observed before T0."""
    px, py = pickup
    dx, dy = dropoff
    egress = -20.0 if py < 0.0 else 20.0
    ingress = -20.0 if dy < 0.0 else 20.0
    distance = abs(py - egress) + abs(dx - px) + abs(egress - ingress) + abs(dy - ingress)
    return {
        'static_path_length_m': max(round(distance, 2), round(1.1 * math.hypot(dx - px, dy - py), 2)),
        'corridor_occupancy_ratio': min(1.0, round(2.0 * sum(peer != robot_id for peer in traffic) / TRAFFIC_WINDOW_S, 3)),
        'reservation_pressure': len(traffic) / fleet_size,
        'start_zone': zone(py),
        'goal_zone': zone(dy),
    }


class EtaWorker:
    def __init__(self):
        home = Path.home()
        interpreter = os.environ.get('SIH_ETA_PYTHON', str(home / '.local/share/sih-eta/venv/bin/python'))
        model_dir = os.environ.get('SIH_ETA_MODEL_DIR', str(home / 'amr_ws/migration/ml-handoff'))
        environment = {key: value for key, value in os.environ.items() if key != 'PYTHONPATH'}
        environment.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
        self.process = subprocess.Popen(
            [interpreter, '-I', '-B', '-u', str(Path(__file__).with_name('eta_worker.py')), model_dir],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding='utf-8', env=environment,
        )

    def predict(self, features):
        started = time.monotonic()
        self.process.stdin.write(json.dumps(features, allow_nan=False) + '\n')
        self.process.stdin.flush()
        if not select.select([self.process.stdout], [], [], 5.0)[0]:
            self.process.kill()
            raise TimeoutError('ETA worker timed out')
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError('ETA worker exited')
        result = json.loads(line)
        if 'error' in result:
            raise ValueError(result['error'])
        prediction = result['predicted_travel_time_s']
        lower, upper = result['lower_bound_s'], result['upper_bound_s']
        if not all(math.isfinite(value) for value in (prediction, lower, upper)) or not 0 <= lower <= prediction <= upper:
            raise ValueError('invalid_model_duration_or_interval')
        result['inference_wall_ms'] = (time.monotonic() - started) * 1000.0
        return result

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.process.stdin.close()
        self.process.stdout.close()


class EtaObserver:
    """Keep model work off ROS callbacks and emit records through the normal logger."""

    def __init__(self, emit, fleet_size, speed, worker):
        self.emit = emit
        self.fleet_size = fleet_size
        self.speed = speed
        self.worker = worker
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.traffic = deque(maxlen=4096)
        self.tasks = {}
        self.attempts = {}
        self.pending = {}
        self.model_errors = []
        self.baseline_errors = []
        self.paired_baseline_errors = []
        self.interval_hits = 0
        self.completed = 0
        self.started = 0

    def remember_task(self, task_id, pickup, dropoff, stamp):
        previous = self.tasks.get(task_id)
        if previous is None or stamp < previous[0]:
            self.tasks[task_id] = (stamp, pickup, dropoff)

    def start(self, identity, t0):
        if identity in self.attempts:
            return
        self.started += 1
        task_id, robot_id, owner_session, epoch, executor_session = identity
        attempt = {
            'task_id': task_id, 'robot_id': robot_id, 'owner_session_id': owner_session,
            'assignment_epoch': epoch, 'executor_session_id': executor_session,
            'prediction_sim_s': t0, 'feature_version': FEATURE_VERSION,
            'fleet_size': self.fleet_size, 'nominal_speed_mps': self.speed,
        }
        self.attempts[identity] = attempt
        task = self.tasks.get(task_id)
        if task is None or task[0] > t0 or not all(math.isfinite(v) for pair in task[1:] for v in pair):
            self._prediction(attempt, 'unavailable', reason='task_geometry_unavailable_at_start')
            return
        cutoff = t0 - TRAFFIC_WINDOW_S
        traffic = [peer for stamp, peer in self.traffic if cutoff <= stamp <= t0]
        features = build_features(task[1], task[2], robot_id, self.fleet_size, traffic)
        attempt['features'] = features
        attempt['baseline_duration_s'] = features['static_path_length_m'] / self.speed
        attempt['traffic_messages'] = len(traffic)
        if self.worker is None:
            self._prediction(attempt, 'baseline', reason='model_worker_unavailable')
        elif len(self.pending) >= MAX_PENDING_PREDICTIONS:
            self._prediction(attempt, 'baseline', reason='model_queue_full')
        else:
            self.pending[identity] = self.executor.submit(self.worker.predict, features)

    def finish(self, identity, stamp, outcome):
        attempt = self.attempts.get(identity)
        if attempt is None or 'finished_sim_s' in attempt or stamp < attempt['prediction_sim_s']:
            return
        attempt.update(finished_sim_s=stamp, outcome=outcome)
        if 'prediction_status' in attempt:
            self._score(attempt)

    def _prediction(self, attempt, status, result=None, reason=None):
        attempt['prediction_status'] = status
        if result is not None:
            attempt.update(result)
        elif status == 'baseline':
            attempt['predicted_travel_time_s'] = attempt['baseline_duration_s']
        if reason:
            attempt['prediction_reason'] = reason
        prediction = {k: v for k, v in attempt.items() if k not in ('finished_sim_s', 'outcome')}
        self.emit({'event_type': 'eta_prediction', **prediction})
        if 'finished_sim_s' in attempt:
            self._score(attempt)

    def _score(self, attempt):
        result = {'event_type': 'eta_outcome', **attempt}
        if attempt['outcome'] == 'completed':
            self.completed += 1
            actual = attempt['finished_sim_s'] - attempt['prediction_sim_s']
            result['actual_travel_time_s'] = actual
            if 'baseline_duration_s' in attempt:
                baseline_error = attempt['baseline_duration_s'] - actual
                result['baseline_signed_error_s'] = baseline_error
                self.baseline_errors.append(baseline_error)
            if 'predicted_travel_time_s' in attempt:
                result['signed_error_s'] = attempt['predicted_travel_time_s'] - actual
                result['absolute_error_s'] = abs(result['signed_error_s'])
            if attempt['prediction_status'] == 'model':
                self.model_errors.append(result['signed_error_s'])
                self.paired_baseline_errors.append(result['baseline_signed_error_s'])
                result['inside_empirical_interval'] = attempt['lower_bound_s'] <= actual <= attempt['upper_bound_s']
                self.interval_hits += result['inside_empirical_interval']
        self.emit(result)

    def drain(self):
        for identity, future in list(self.pending.items()):
            if not future.done():
                continue
            del self.pending[identity]
            attempt = self.attempts[identity]
            try:
                result = future.result()
            except (OSError, ValueError, RuntimeError, TypeError, KeyError) as error:
                self._prediction(attempt, 'baseline', reason=str(error) or type(error).__name__)
            else:
                self._prediction(attempt, 'model', result=result)

    def close(self, stamp):
        self.drain()
        for identity, future in self.pending.items():
            future.cancel()
            self._prediction(self.attempts[identity], 'baseline', reason='run_ended_before_inference')
        self.pending.clear()
        self.executor.shutdown(wait=False, cancel_futures=True)
        if self.worker:
            self.worker.close()
        for identity, attempt in self.attempts.items():
            if 'finished_sim_s' not in attempt:
                self.finish(identity, max(stamp, attempt['prediction_sim_s']), 'unfinished')
        n = len(self.model_errors)
        b = len(self.baseline_errors)
        self.emit({
            'event_type': 'eta_run_summary',
            'feature_version': FEATURE_VERSION,
            'attempts_started': self.started,
            'completed_attempts': self.completed,
            'model_scored': n,
            'baseline_scored': b,
            'model_mae_s': sum(map(abs, self.model_errors)) / n if n else None,
            'model_mean_signed_error_s': sum(self.model_errors) / n if n else None,
            'baseline_mae_s': sum(map(abs, self.baseline_errors)) / b if b else None,
            'baseline_mae_on_model_scored_s': sum(map(abs, self.paired_baseline_errors)) / n if n else None,
            'empirical_interval_coverage': self.interval_hits / n if n else None,
        })
