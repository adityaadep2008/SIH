"""Exercise pre-bid shadow snapshots with no ROS graph or simulator."""

from concurrent.futures import Future
from types import SimpleNamespace

from sih_amr_fleet.eta_bid_shadow import EtaBidShadow


class CapturedExecutor:
    def __init__(self):
        self.requests = []

    def submit(self, _predict, features):
        future = Future()
        self.requests.append((dict(features), future))
        return future


def setup():
    events = []
    clock = SimpleNamespace(sim=100.0)
    observer = SimpleNamespace(fleet_size=2, traffic=[], worker=object(), executor=CapturedExecutor())
    shadow = EtaBidShadow(events.append, lambda: clock.sim, observer, ('robot_1', 'robot_2'))
    return shadow, observer, events, clock


def test_snapshots_are_candidate_specific_and_exclude_future_data():
    shadow, observer, events, clock = setup()
    shadow.remember_pose('robot_1', 99.8, (0.0, 0.0), True)
    shadow.remember_pose('robot_2', 99.9, (5.0, 0.0), True)
    shadow.remember_pose('robot_2', 100.1, (100.0, 0.0), True)
    shadow.remember_corridor('robot_1', 89.0)
    shadow.remember_corridor('robot_2', 95.0)
    shadow.remember_corridor('robot_2', 100.1)
    publication = ('source', 'task_session', 1)
    shadow.observe_task('t1', publication, 99.9, (0.0, 0.0), (10.0, 10.0))
    shadow.observe_task('t1', publication, 99.9, (0.0, 0.0), (10.0, 10.0))
    assert len(observer.executor.requests) == 2
    one, two = (item[0] for item in observer.executor.requests)
    assert two['static_path_length_m'] == one['static_path_length_m'] + 5
    assert one['reservation_pressure'] == two['reservation_pressure'] == 0.5
    assert one['corridor_occupancy_ratio'] == 0.2
    assert two['corridor_occupancy_ratio'] == 0.0
    shadow.remember_corridor('robot_1', 100.3)
    assert one['reservation_pressure'] == 0.5
    assert clock.sim == 100.0
    assert events == []


def test_shadow_pairs_first_bid_and_distinguishes_late_or_same_tick():
    shadow, observer, events, clock = setup()
    shadow.remember_pose('robot_1', 99.9, (1.0, 0.0), True)
    shadow.remember_pose('robot_2', 99.9, (3.0, 0.0), True)
    shadow.observe_task('t1', ('source', 'task_session', 1), 99.9, (0.0, 0.0), (10.0, 10.0))
    estimate = {'predicted_travel_time_s': 60.0}
    observer.executor.requests[0][1].set_result((estimate, 100.05, 1))
    observer.executor.requests[1][1].set_result((estimate, 100.2, 1))
    clock.sim = 100.2
    shadow.observe_bid('t1', 'robot_1', 'bidder_1', 1, 100.05, 9.0)
    shadow.observe_bid('t1', 'robot_1', 'bidder_1', 1, 100.1, 8.0)
    shadow.observe_bid('t1', 'robot_2', 'bidder_2', 1, 100.1, 10.0)
    shadow.drain()
    shadow.close()
    comparisons = [e for e in events if e['event_type'] == 'eta_shadow_bid_comparison']
    assert [(e['timing'], e['bid_score']) for e in comparisons] == [
        ('same_sim_tick_unproven', 9.0), ('after_bid_sim', 10.0),
    ]
    assert all(not e['received_at_bidder_verified'] for e in comparisons)
    assert events[-1]['first_bids'] == 2


def test_missing_pose_and_quiet_window_are_reported_separately():
    shadow, observer, events, clock = setup()
    shadow.remember_pose('robot_1', 99.9, (0.0, 0.0), True)
    shadow.remember_pose('robot_2', 97.0, (1.0, 0.0), True)
    shadow.observe_task('t1', ('source', 'task_session', 1), 99.9, (0.0, 0.0), (10.0, 10.0))
    assert len(observer.executor.requests) == 1
    assert events[-1]['prediction_reason'] == 'candidate_pose_unavailable'
    assert events[-1]['traffic_status'] == 'no_events_observed'
    clock.sim = 10.0
    shadow.check_clock()
    assert observer.executor.requests[0][1].cancelled()
    assert not shadow.poses
    assert shadow.clock_epoch == 1
