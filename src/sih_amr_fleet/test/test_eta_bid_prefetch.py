"""Bid readiness tests using supplied futures and no running ROS graph."""

from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from sih_amr_fleet.eta_bid_prefetch import BidEtaCache, BidForecastQueue, forecast_window, task_identity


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
    assert request(cache, 20.6) is None
    refresh = request(cache, 20.8)
    cache.receive({**refresh, 'prediction_status': 'unavailable',
                   'prediction_reason': 'model_queue_full'}, 20.9)
    assert cache.freeze(first['candidate_key'], 'task', 20.95, 25., True, 1)['eta_ready']
    assert not cache.freeze(first['candidate_key'], 'task', 21.1, 25., True, 2)['eta_ready']


def test_malformed_model_is_ignored_before_bid_callback():
    cache = BidEtaCache('robot_1', 'session')
    first = request(cache, 20.)
    cache.receive({**first, 'prediction_status': 'model', 'model_version': 'final_v1',
                   'feature_version': 'final_v1_bid_live_proxy_2', 'predicted_travel_time_s': -1.}, 20.1)
    outcome = cache.freeze(first['candidate_key'], 'task', 20.2, 25., True, 1)
    assert not outcome['eta_ready']
    assert outcome['bid_score'] == 25.


def test_busy_robot_only_prefetches_when_its_final_dwell_is_near_done():
    robots = {'robot_1', 'robot_2', 'robot_3', 'robot_4'}
    busy = {'robot_1', 'robot_2', 'robot_3'}
    assert forecast_window('robot_1', robots, busy, set()) == (0, 0)
    assert forecast_window('robot_4', robots, busy, set()) == (2, 2)
    assert forecast_window('robot_1', robots, busy, {'robot_1'}) == (0, 4)
    assert forecast_window('robot_4', robots, busy, {'robot_1'}) == (2, 4)


def test_short_window_exit_preserves_a_recent_request_and_result():
    cache = BidEtaCache('robot_1', 'session')
    first = request(cache, 20.)
    cache.prune(set(), 20.2)
    cache.receive({**first, 'prediction_status': 'model', 'model_version': 'final_v1',
                   'feature_version': 'final_v1_bid_live_proxy_2', 'predicted_travel_time_s': 80.}, 20.3)
    assert cache.freeze(first['candidate_key'], 'task', 20.4, 25., True, 1)['eta_ready']
    cache.prune(set(), 21.1)
    assert cache.freeze(first['candidate_key'], 'task', 21.2, 25., True, 2)['eta_reason'] == 'request_not_sent'


def test_exact_vector_reuse_has_fresh_snapshot_and_no_inference_latency():
    clock = [20.]
    futures, records = [], []
    def submit(_predict, _features):
        future = Future()
        futures.append(future)
        return future
    observer = SimpleNamespace(worker=SimpleNamespace(predict=None), executor=SimpleNamespace(submit=submit))
    cache = BidEtaCache('robot_1', 'session')
    worker = BidForecastQueue(observer, records.append,
                              lambda _robot, value: cache.receive(value, clock[0]),
                              lambda: clock[0], ['robot_1'])
    worker.request(request(cache, 20.))
    futures[0].set_result(dict(model_version='final_v1', predicted_travel_time_s=100., inference_wall_ms=5.))
    worker.drain()
    clock[0] = 21.2
    worker.request(request(cache, 21.2))
    assert len(futures) == 1
    assert records[-1]['forecast_origin'] == 'exact_cache'
    assert records[-1]['snapshot_sim_s'] == 21.2
    assert 'inference_wall_ms' not in records[-1]
    assert cache.freeze('task:20:0', 'task', 21.3, 25., True, 1)['eta_ready']


def test_queue_coalesces_waiting_candidates_and_prefers_urgent_work():
    clock = [20.]
    futures, records = [], []
    def submit(_predict, _features):
        future = Future()
        futures.append(future)
        return future
    observer = SimpleNamespace(worker=SimpleNamespace(predict=None), executor=SimpleNamespace(submit=submit))
    cache = BidEtaCache('robot_1', 'session')
    worker = BidForecastQueue(observer, records.append, lambda *_: None,
                              lambda: clock[0], ['robot_1'])
    worker.request(request(cache, 20., 'running'))
    worker.request(request(cache, 20., 'speculative'))
    worker.request({**request(cache, 20., 'urgent'), 'urgent': True, 'pose': (0., 4.)})
    clock[0] = 20.5
    newest = {**request(cache, 20.5, 'urgent'), 'urgent': True, 'pose': (0., 5.)}
    worker.request(newest)
    assert len(futures) == 1
    futures[0].set_result(dict(model_version='final_v1', predicted_travel_time_s=100.))
    worker.drain()
    active = next(iter(worker.pending.values()))[0]
    assert active['request_seq'] == newest['request_seq']
    assert active['coalesced_requests'] == 1
    # The speculative request had the exact same inputs as the first result.
    assert next(e for e in records if e['candidate_key'] == 'speculative')['forecast_origin'] == 'exact_cache'


def test_saturated_queue_keeps_urgent_over_speculative(monkeypatch):
    monkeypatch.setattr('sih_amr_fleet.eta_bid_prefetch.MAX_PENDING', 1)
    futures, records = [], []
    def submit(_predict, _features):
        future = Future()
        futures.append(future)
        return future
    observer = SimpleNamespace(worker=SimpleNamespace(predict=None), executor=SimpleNamespace(submit=submit))
    cache = BidEtaCache('robot_1', 'session')
    worker = BidForecastQueue(observer, records.append, lambda *_: None, lambda: 20., ['robot_1'])
    worker.request(request(cache, 20., 'running'))
    worker.request(request(cache, 20., 'speculative'))
    worker.request({**request(cache, 20., 'urgent'), 'urgent': True})
    assert [r['candidate_key'] for r in worker.waiting.values()] == ['urgent']
    assert records[-1]['prediction_reason'] == 'queued_request_displaced_by_urgent'


def test_expired_waiting_candidate_never_reaches_model():
    clock = [20.]
    futures, records = [], []
    def submit(_predict, _features):
        future = Future()
        futures.append(future)
        return future
    observer = SimpleNamespace(worker=SimpleNamespace(predict=None), executor=SimpleNamespace(submit=submit))
    cache = BidEtaCache('robot_1', 'session')
    worker = BidForecastQueue(observer, records.append, lambda *_: None, lambda: clock[0], ['robot_1'])
    worker.request(request(cache, 20., 'running'))
    worker.request(request(cache, 20., 'waiting'))
    clock[0] = 21.2
    worker.drain()
    assert len(futures) == 1
    assert records[-1]['candidate_key'] == 'waiting'
    assert records[-1]['prediction_reason'] == 'expired_before_inference'


def test_cbba_eta_freeze_counts_only_new_open_auction_bids(monkeypatch):
    import rclpy
    from geometry_msgs.msg import Pose2D
    from sih_amr_interfaces.msg import Task, TaskConsensus

    from sih_amr_fleet.cbba_node import CbbaNode

    monkeypatch.setenv('SIH_ETA_ENABLED', 'true')
    monkeypatch.setenv('SIH_ETA_BID_SHADOW', 'true')
    monkeypatch.setenv('SIH_ETA_BID_SCORING', 'false')
    if not rclpy.ok():
        rclpy.init()
    node = CbbaNode()
    try:
        node.pose = Pose2D()
        now = node.get_clock().now().nanoseconds / 1e9
        records, packets = [], []
        monkeypatch.setattr(node, 'publish_eta_event', lambda _pub, record: records.append(record))
        monkeypatch.setattr(node, 'publish_consensus', packets.append)
        for name in ('executing', 'committed_unconfirmed', 'open'):
            task = Task(task_id=name)
            task.expires_at.sec = int(now) + 60
            node.tasks[name] = task
            node.own_bids[name] = (1015., 1)
        node.executing_tasks['executing'] = ('robot_2', now)
        node.execution_confirmed_tasks.add('executing')
        node.executing_tasks['committed_unconfirmed'] = ('robot_3', now)
        node.bid_views['committed_unconfirmed'] = {}

        node.run_round()
        assert node.own_bids['executing'][0] < 1000.
        assert [(m.task_id, m.event) for m in packets] == [
            ('executing', TaskConsensus.CLAIM),
            ('committed_unconfirmed', TaskConsensus.BID),
            ('committed_unconfirmed', TaskConsensus.CLAIM),
            ('open', TaskConsensus.BID),
        ]
        assert [(e['task_id'], e['competitive']) for e in records] == [('open', True)]

        node.run_round()
        assert len(records) == 1
    finally:
        node.destroy_node()


@pytest.mark.parametrize(('scoring', 'travel', 'forecast_age', 'busy', 'expected', 'reason'), [
    (False, 100., 0., False, 90., None),
    (True, 100., 0., False, 100., 'delay_applied'),
    (True, 500., 0., False, 520., 'delay_applied'),
    (True, 100., 2., False, 90., 'snapshot_expired'),
    (True, 100., 0., True, 1090., 'ineligible_for_scoring'),
    (True, 1009.99999, 0., False, 1000., 'noncompetitive_baseline'),
    (True, 1009., 0., False, 999., 'would_cross_busy_floor'),
])
def test_cbba_eta_scoring_at_bid_freeze(monkeypatch, scoring, travel, forecast_age, busy, expected, reason):
    import rclpy
    from geometry_msgs.msg import Pose2D
    from sih_amr_interfaces.msg import Task, TaskConsensus

    from sih_amr_fleet.cbba_node import CbbaNode

    monkeypatch.setenv('SIH_ETA_ENABLED', 'true')
    monkeypatch.setenv('SIH_ETA_BID_SHADOW', 'true')
    monkeypatch.setenv('SIH_ETA_BID_SCORING', str(scoring).lower())
    if not rclpy.ok():
        rclpy.init()
    node = CbbaNode()
    try:
        node.pose = Pose2D()
        now = node.get_clock().now().nanoseconds / 1e9
        monkeypatch.setattr('sih_amr_fleet.cbba_node.now_seconds', lambda _node: now)
        task = Task(task_id='open', priority=100, pickup_wait_s=2., dropoff_wait_s=3.)
        task.expires_at.sec = int(now) + 60
        node.tasks[task.task_id] = task
        if busy:
            node.busy_robots[node.robot_id] = ('other', now)
        monkeypatch.setattr(node, 'nominal_travel_time', lambda _task: travel)
        packets, records = [], []
        monkeypatch.setattr(node, 'publish_eta_event', lambda _pub, record: records.append(record))
        monkeypatch.setattr(node, 'publish_consensus', packets.append)

        snapshot = now - forecast_age
        eta = request(node.eta_bid_cache, snapshot, task_identity(task))
        node.eta_bid_cache.receive({
            **eta, 'feature_version': 'final_v1_bid_live_proxy_2',
            'model_version': 'final_v1', 'prediction_status': 'model',
            'predicted_travel_time_s': travel + 100.,
        }, snapshot)
        node.run_round()

        assert packets[-1].event == TaskConsensus.BID
        assert packets[-1].winning_bid == expected
        assert len(records) == 1
        assert records[0]['eta_scoring_reason' if scoring else 'eta_reason'] == (
            reason if scoring else 'fresh_forecast_received'
        )
        assert records[0]['eta_applied'] is (reason == 'delay_applied')
        if reason == 'delay_applied':
            assert records[0]['eta_reference_duration_s'] == travel + 5.
            assert records[0]['baseline_bid_score'] == travel - 10.
            assert records[0]['bid_score'] == expected

        # A new forecast arriving after the bid froze can never revise it.
        if scoring and not busy and expected < 1000.:
            now += 0.8
            latest = request(node.eta_bid_cache, now, task_identity(task))
            node.eta_bid_cache.receive({
                **latest, 'feature_version': 'final_v1_bid_live_proxy_2',
                'model_version': 'final_v1', 'prediction_status': 'model',
                'predicted_travel_time_s': 1.,
            }, now)
            node.run_round()
            assert packets[-1].winning_bid == expected
            assert len(records) == 1
        elif busy:
            # A legitimate busy-to-idle recompute can use the still-fresh forecast.
            node.busy_robots.clear()
            node.run_round()
            assert packets[-1].winning_bid == 100.
            assert records[-1]['eta_applied']
    finally:
        node.destroy_node()
