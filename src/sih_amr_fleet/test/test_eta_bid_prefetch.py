"""Bid readiness tests using supplied futures and no running ROS graph."""

from concurrent.futures import Future
from types import SimpleNamespace

from sih_amr_fleet.eta_bid_prefetch import BidEtaCache, BidForecastQueue


def request(cache, at, key='task:20:0'):
    return cache.request(key, 'task', (0., 0.), at, (5., 0.), (10., 0.), at)


def test_bid_cache_refreshes_and_keeps_latest_valid_delivery():
    cache = BidEtaCache('robot_1', 'session')
    first = request(cache, 20.)
    assert request(cache, 20.2) is None
    new = request(cache, 20.6)
    model = dict(feature_version='final_v1_bid_live_proxy_2', model_version='final_v1',
                 prediction_status='model', predicted_travel_time_s=100.)
    cache.receive({**new, **model}, 20.7)
    cache.receive({**first, **model}, 20.8)
    bid = cache.freeze(first['candidate_key'], 'task', 21., 25., True, 1)
    assert bid['eta_ready'] and not bid['eta_applied']
    assert bid['bid_score'] == 25.
    assert bid['request_seq'] == new['request_seq']
    expired = cache.freeze(first['candidate_key'], 'task', 22., 26., True, 2)
    assert expired['eta_reason'] == 'snapshot_expired'
    assert expired['bid_score'] == 26.


def test_robot_session_and_clock_reset_cannot_reuse_a_forecast():
    cache = BidEtaCache('robot_1', 'session')
    first = request(cache, 20.)
    cache.receive({**first, 'bidder_session_id': 'old'}, 20.1)
    assert not cache.freeze(first['candidate_key'], 'task', 20.2, 25., True, 1)['eta_ready']
    cache.advance(5.)
    assert cache.freeze(first['candidate_key'], 'task', 5.1, 25., True, 2)['eta_reason'] == 'request_not_sent'


def test_collector_forecast_arrives_before_freeze_with_no_future_messages():
    clock = [20.]
    future = Future()
    requests = []
    records = []
    cache = BidEtaCache('robot_1', 'session')
    def submit(_predict, features):
        requests.append(features)
        return future
    observer = SimpleNamespace(worker=SimpleNamespace(predict=None),
                               executor=SimpleNamespace(submit=submit))
    worker = BidForecastQueue(observer, records.append,
                              lambda _robot, value: cache.receive(value, clock[0]),
                              lambda: clock[0], ['robot_1', 'robot_2'])
    worker.remember_corridor(19., 'robot_2')
    first = request(cache, 20.)
    worker.remember_corridor(19.5, 'robot_2')  # Received after the candidate snapshot.
    worker.request(first)
    assert requests[0]['reservation_pressure'] == 0.5
    assert requests[0]['corridor_occupancy_ratio'] == 0.2
    future.set_result(dict(model_version='final_v1', predicted_travel_time_s=100.))
    clock[0] = 20.2
    worker.drain()
    bid = cache.freeze(first['candidate_key'], 'task', 20.3, 25., True, 1)
    assert bid['eta_ready']
    assert records[0]['event_type'] == 'eta_bid_forecast'


def test_failed_refresh_keeps_the_previous_fresh_model_result():
    cache = BidEtaCache('robot_1', 'session')
    first = request(cache, 20.)
    cache.receive({**first, 'prediction_status': 'model', 'model_version': 'final_v1',
                   'feature_version': 'final_v1_bid_live_proxy_2', 'predicted_travel_time_s': 80.}, 20.1)
    refresh = request(cache, 20.6)
    cache.receive({**refresh, 'prediction_status': 'unavailable',
                   'prediction_reason': 'model_queue_full'}, 20.7)
    assert cache.freeze(first['candidate_key'], 'task', 20.8, 25., True, 1)['eta_ready']
    assert not cache.freeze(first['candidate_key'], 'task', 21.1, 25., True, 2)['eta_ready']


def test_malformed_model_is_ignored_before_bid_callback():
    cache = BidEtaCache('robot_1', 'session')
    first = request(cache, 20.)
    cache.receive({**first, 'prediction_status': 'model', 'model_version': 'final_v1',
                   'feature_version': 'final_v1_bid_live_proxy_2', 'predicted_travel_time_s': -1.}, 20.1)
    outcome = cache.freeze(first['candidate_key'], 'task', 20.2, 25., True, 1)
    assert not outcome['eta_ready']
    assert outcome['bid_score'] == 25.
