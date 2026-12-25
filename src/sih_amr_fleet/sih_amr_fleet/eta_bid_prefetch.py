"""Bounded bidder-side shadow ETA cache and recorder-side inference queue."""

from collections import deque
import json
import math
import time

from .eta_observer import TRAFFIC_WINDOW_S, build_features


REQUEST_TOPIC = '/fleet/eta_bid_request'
FREEZE_TOPIC = '/fleet/eta_bid_freeze'
SCHEMA = 'final_v1_bid_live_proxy_2'
MODEL = 'final_v1'
MAX_AGE_S = 1.0
REFRESH_S = 0.4
MAX_PENDING = 16


def task_identity(task):
    return f'{task.task_id}:{task.created_at.sec}:{task.created_at.nanosec}'


def response_topic(robot_id):
    return f'/{robot_id}/eta_bid_forecast'


def encode(payload):
    return json.dumps(payload, allow_nan=False, separators=(',', ':'))


class BidEtaCache:
    def __init__(self, robot_id, session):
        self.robot_id = robot_id
        self.session = session
        self.requests = {}
        self.responses = {}
        self.sequence = 0
        self.last_clock = None

    def advance(self, now):
        if self.last_clock is not None and now < self.last_clock:
            self.requests.clear()
            self.responses.clear()
        self.last_clock = now

    def request(self, key, task_id, pose, pose_stamp, pickup, dropoff, now):
        self.advance(now)
        if pose_stamp is None or not 0 <= now - pose_stamp <= MAX_AGE_S:
            return None
        if not all(math.isfinite(n) for n in (*pose, *pickup, *dropoff)):
            return None
        if now - self.requests.get(key, (-math.inf, None))[0] < REFRESH_S:
            return None
        self.sequence += 1
        self.requests[key] = now, self.sequence
        return {
            'candidate_key': key, 'task_id': task_id, 'robot_id': self.robot_id,
            'bidder_session_id': self.session, 'request_seq': self.sequence,
            'snapshot_sim_s': now, 'snapshot_monotonic_ns': time.monotonic_ns(),
            'pose_source_sim_s': pose_stamp,
            'pose': pose, 'pickup': pickup, 'dropoff': dropoff,
        }

    def receive(self, value, now):
        self.advance(now)
        key = value['candidate_key']
        if value['robot_id'] != self.robot_id or value['bidder_session_id'] != self.session:
            return
        if key not in self.requests or value['request_seq'] > self.requests[key][1]:
            return
        snapshot = value['snapshot_sim_s']
        pose_stamp = value['pose_source_sim_s']
        if not all(math.isfinite(stamp) for stamp in (snapshot, pose_stamp)) or not 0 <= now - snapshot <= MAX_AGE_S:
            return
        if value.get('prediction_status') == 'model':
            prediction = value.get('predicted_travel_time_s', math.nan)
            if (value.get('feature_version') != SCHEMA or value.get('model_version') != MODEL
                    or not math.isfinite(prediction) or prediction < 0):
                return
        previous = self.responses.get(key)
        if previous is not None:
            if value['request_seq'] <= previous['request_seq']:
                return
            if (value.get('prediction_status') != 'model' and previous.get('prediction_status') == 'model'
                    and 0 <= now - previous['snapshot_sim_s'] <= MAX_AGE_S
                    and 0 <= now - previous['pose_source_sim_s'] <= MAX_AGE_S):
                return
        self.responses[key] = {**value, 'bidder_received_sim_s': now,
                               'bidder_received_monotonic_ns': time.monotonic_ns()}

    def prune(self, active_keys):
        for key in self.requests.keys() - active_keys:
            self.forget(key)

    def forget(self, key):
        self.requests.pop(key, None)
        self.responses.pop(key, None)

    def freeze(self, key, task_id, now, score, competitive, generation):
        self.advance(now)
        result = self.responses.get(key)
        reason = 'request_not_sent' if key not in self.requests else 'forecast_not_received'
        if result is not None:
            if not 0 <= now - result['snapshot_sim_s'] <= MAX_AGE_S:
                reason = 'snapshot_expired'
            elif result.get('prediction_status') != 'model':
                reason = result.get('prediction_reason', 'model_unavailable')
            elif (
                result.get('feature_version') != SCHEMA or result.get('model_version') != MODEL
                or not math.isfinite(result.get('predicted_travel_time_s', math.nan))
                or not 0 <= now - result['pose_source_sim_s'] <= MAX_AGE_S
            ):
                reason = 'invalid_or_stale_forecast'
            else:
                reason = 'fresh_forecast_received'
        return {
            **(result or {}), 'event_type': 'eta_bid_freeze', 'task_id': task_id,
            'candidate_key': key, 'robot_id': self.robot_id, 'bidder_session_id': self.session,
            'bid_generation': generation, 'freeze_sim_s': now, 'freeze_monotonic_ns': time.monotonic_ns(),
            'bid_score': score if math.isfinite(score) else None, 'competitive': competitive,
            'eta_ready': reason == 'fresh_forecast_received', 'eta_reason': reason,
            'eta_applied': False,
        }


class BidForecastQueue:
    def __init__(self, observer, emit, deliver, now, robot_ids):
        self.observer = observer
        self.emit = emit
        self.deliver = deliver
        self.now = now
        self.robot_ids = set(robot_ids)
        self.pending = {}
        self.latest = {}
        self.traffic = deque(maxlen=4096)
        self.last_clock = None

    def remember_corridor(self, stamp, robot):
        self.traffic.append((stamp, robot, time.monotonic_ns()))

    def request(self, request):
        cutoff = request['snapshot_sim_s']
        now = self.now()
        robot_id = request['robot_id']
        if self.last_clock is not None and now < self.last_clock:
            for _, future in self.pending.values():
                future.cancel()
            self.pending.clear()
            self.latest.clear()
            self.traffic.clear()
        self.last_clock = now
        # The two ROS processes can receive adjacent /clock ticks in either
        # order. Real freshness is checked at the bidder again at freeze.
        if robot_id not in self.robot_ids or not math.isfinite(cutoff) or not -0.2 <= now - cutoff <= MAX_AGE_S:
            return
        source = robot_id, request['bidder_session_id']
        key = *source, request['candidate_key']
        if request['request_seq'] <= self.latest.get(source, -1):
            return
        self.latest[source] = request['request_seq']
        previous = self.pending.get(key)
        if previous is not None and not previous[1].cancel():
            # Let the in-flight result through if it is still fresh. The next
            # refresh will pick up a newer snapshot.
            return
        self.pending.pop(key, None)
        traffic = [
            peer for stamp, peer, observed_ns in self.traffic
            if cutoff - TRAFFIC_WINDOW_S <= stamp <= cutoff and observed_ns <= request['snapshot_monotonic_ns']
        ]
        features = build_features(request['pickup'], request['dropoff'], robot_id, len(self.robot_ids), traffic)
        features['static_path_length_m'] = round(
            features['static_path_length_m'] + math.dist(request['pose'], request['pickup']), 2,
        )
        record = {
            **request, 'features': features, 'feature_version': SCHEMA,
            'traffic_messages': len(traffic), 'traffic_status': 'events_observed' if traffic else 'no_events_observed',
            'training_feature_parity': False,
        }
        if self.observer.worker is None:
            self.publish(record, reason='model_worker_unavailable')
        elif len(self.pending) >= MAX_PENDING:
            self.publish(record, reason='model_queue_full')
        else:
            self.pending[key] = record, self.observer.executor.submit(self.observer.worker.predict, features)

    def publish(self, record, result=None, reason=None):
        data = {**record, **(result or {}), 'ready_sim_s': self.now(),
                'prediction_status': 'model' if result is not None else 'unavailable'}
        if reason:
            data['prediction_reason'] = reason
        self.emit({'event_type': 'eta_bid_forecast', **data})
        self.deliver(data['robot_id'], data)

    def drain(self):
        for key, (record, future) in list(self.pending.items()):
            if not future.done():
                continue
            del self.pending[key]
            try:
                result = future.result()
            except (OSError, ValueError, RuntimeError, TypeError, KeyError) as error:
                self.publish(record, reason=str(error) or type(error).__name__)
            else:
                self.publish(record, result)
