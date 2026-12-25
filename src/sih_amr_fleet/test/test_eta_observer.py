"""ETA feature timing and telemetry tests without Gazebo or fleet processes."""

from concurrent.futures import Future
import pytest

from sih_amr_fleet.eta_observer import EtaObserver, build_features


class Predictor:
    def predict(self, features):
        raise AssertionError('Tests provide a completed prediction instead')

    def close(self):
        pass


def test_live_features_keep_supplied_model_schema():
    features = build_features((0.0, -5.0), (3.0, 5.1), 'robot_1', 4, ['robot_1', 'robot_2'])
    assert features == {
        'static_path_length_m': 72.9, 'corridor_occupancy_ratio': 0.2,
        'reservation_pressure': 0.5, 'start_zone': 'Central', 'goal_zone': 'North',
    }


def test_records_one_model_score_for_the_same_attempt(monkeypatch):
    events = []
    observer = EtaObserver(events.append, 4, 0.46, Predictor())
    future = Future()
    monkeypatch.setattr(observer.executor, 'submit', lambda *_: future)
    identity = ('task_1', 'robot_1', 'owner1', 1, 'executor1')
    observer.remember_task('task_1', (1.0, -20.0), (3.0, 20.0), 20.0)
    observer.traffic.extend([(19.9, 'robot_2'), (25.0, 'robot_2'), (31.0, 'robot_2')])
    observer.start(identity, 30.0)
    observer.start(identity, 30.1)
    observer.finish(('task_1', 'robot_1', 'owner1', 2, 'executor1'), 90.0, 'completed')
    observer.finish(identity, 95.0, 'completed')
    observer.finish(identity, 96.0, 'completed')
    future.set_result({'predicted_travel_time_s': 60.0, 'lower_bound_s': 50.0, 'upper_bound_s': 70.0})
    observer.drain()
    observer.close(95.0)
    prediction, outcome, summary = events
    assert prediction['features']['reservation_pressure'] == 0.25
    assert outcome['actual_travel_time_s'] == 65.0
    assert outcome['signed_error_s'] == -5.0
    assert outcome['inside_empirical_interval']
    assert summary['model_mae_s'] == 5.0
    assert summary['model_scored'] == summary['completed_attempts'] == 1


def test_baseline_is_reported_separately_and_unfinished_is_not_scored():
    events = []
    observer = EtaObserver(events.append, 4, 0.46, None)
    one = ('task_1', 'robot_1', 'owner', 1, 'executor')
    two = ('task_2', 'robot_2', 'owner', 1, 'executor')
    observer.remember_task('task_1', (0.0, -20.0), (10.0, -20.0), 8.0)
    observer.start(one, 10.0)
    observer.start(two, 11.0)
    observer.finish(one, 40.0, 'completed')
    observer.close(45.0)
    assert [e['prediction_status'] for e in events if e['event_type'] == 'eta_prediction'] == ['baseline', 'unavailable']
    assert [e['outcome'] for e in events if e['event_type'] == 'eta_outcome'] == ['completed', 'unfinished']
    assert events[-1]['baseline_mae_s'] == pytest.approx(abs(11.0 / 0.46 - 30.0))
    assert events[-1]['model_mae_s'] is None
