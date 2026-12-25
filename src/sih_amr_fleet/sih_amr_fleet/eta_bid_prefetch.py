"""Bounded bidder-side shadow ETA cache and recorder-side inference queue."""

from collections import OrderedDict, deque
from functools import partial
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
PREFETCH_LEAD_S = 0.8
REFRESH_HEADROOM_S = 0.3
MAX_PENDING = 16
RESULT_CACHE_SIZE = 512
INVALID_DURATION = 'invalid_model_duration_or_interval'


def auction_width(fleet_size, idle_count):
    return max(1, min(fleet_size, idle_count * 2))


def forecast_window(robot_id, robot_ids, busy, finishing):
    """Mirror the active window and project only imminent busy-to-idle transitions."""
    if robot_id in busy and robot_id not in finishing:
        return 0, 0
    idle_count = sum(rid not in busy for rid in robot_ids)
    active = 0 if robot_id in busy else auction_width(len(robot_ids), idle_count)
    upcoming = auction_width(len(robot_ids), idle_count + len(finishing))
    return active, upcoming


def forecast_deadline(record):
    return min(record['snapshot_sim_s'], record['pose_source_sim_s']) + MAX_AGE_S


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

    def request(self, key, task_id, pose, pose_stamp, pickup, dropoff, now, urgent=False):
        self.advance(now)
        if pose_stamp is None or not 0 <= now - pose_stamp <= MAX_AGE_S:
            return None
        if not all(math.isfinite(n) for n in (*pose, *pickup, *dropoff)):
            return None
        previous = self.responses.get(key)
        if (previous and previous.get('prediction_status') == 'model'
                and forecast_deadline(previous) - now > REFRESH_HEADROOM_S):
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
            'pose': pose, 'pickup': pickup, 'dropoff': dropoff, 'urgent': urgent,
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

    def prune(self, active_keys, now):
        self.advance(now)
        for key in self.requests.keys() - active_keys:
            if now - self.requests[key][0] > MAX_AGE_S:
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
        self.waiting = {}
        self.results = OrderedDict()
        self.latest = {}
        self.traffic = deque(maxlen=4096)
        self.last_clock = None

    def remember_corridor(self, stamp, robot):
        self.advance()
        self.traffic.append((stamp, robot, time.monotonic_ns()))

    def advance(self):
        now = self.now()
        if self.last_clock is not None and now < self.last_clock:
            for _, future in self.pending.values():
                future.cancel()
            self.pending.clear()
            self.waiting.clear()
            self.latest.clear()
            self.traffic.clear()
        self.last_clock = now
        return now

    def request(self, request):
        cutoff = request['snapshot_sim_s']
        now = self.advance()
        robot_id = request['robot_id']
        # The two ROS processes can receive adjacent /clock ticks in either
        # order. Real freshness is checked at the bidder again at freeze.
        if robot_id not in self.robot_ids or not math.isfinite(cutoff) or not -0.2 <= now - cutoff <= MAX_AGE_S:
            return
        source = robot_id, request['bidder_session_id']
        key = *source, request['candidate_key']
        if request['request_seq'] <= self.latest.get(source, -1):
            return
        self.latest[source] = request['request_seq']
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
        else:
            self.enqueue(key, record)

    def enqueue(self, key, record):
        previous = self.waiting.get(key)
        if previous is None and len(self.waiting) >= MAX_PENDING:
            speculative = [k for k, value in self.waiting.items() if not value.get('urgent', False)]
            if not record.get('urgent', False) or not speculative:
                self.publish(record, reason='model_queue_full')
                return
            displaced = max(speculative, key=lambda k: forecast_deadline(self.waiting[k]))
            self.publish(self.waiting.pop(displaced), reason='queued_request_displaced_by_urgent')
        record['coalesced_requests'] = previous['coalesced_requests'] + 1 if previous else 0
        self.waiting[key] = record
        self.dispatch()

    @staticmethod
    def signature(record):
        return MODEL, SCHEMA, tuple(sorted(record['features'].items()))

    def predict_before_deadline(self, deadline, features):
        # The executor is shared with task-start estimates. Check again when
        # the worker actually starts, after any time spent in that queue.
        if self.now() > deadline:
            raise TimeoutError('expired_before_inference')
        return self.observer.worker.predict(features)

    def dispatch(self):
        for key, record in list(self.waiting.items()):
            if self.now() > forecast_deadline(record):
                del self.waiting[key]
                self.publish(record, reason='expired_before_inference')
                continue
            signature = self.signature(record)
            if signature in self.results:
                result, reason = self.results[signature]
                self.results.move_to_end(signature)
                del self.waiting[key]
                self.publish(record, result, reason, origin='exact_cache')
        if self.pending or not self.waiting:
            return
        key = min(self.waiting, key=lambda k: (
            not self.waiting[k].get('urgent', False), forecast_deadline(self.waiting[k]),
        ))
        record = self.waiting.pop(key)
        predict = partial(self.predict_before_deadline, forecast_deadline(record))
        self.pending[key] = record, self.observer.executor.submit(predict, record['features'])

    def publish(self, record, result=None, reason=None, origin='none'):
        data = {**record, **(result or {}), 'ready_sim_s': self.now(), 'forecast_origin': origin,
                'prediction_status': 'model' if result is not None else 'unavailable'}
        if reason:
            data['prediction_reason'] = reason
        self.emit({'event_type': 'eta_bid_forecast', **data})
        self.deliver(data['robot_id'], data)

    def drain(self):
        self.advance()
        for key, (record, future) in list(self.pending.items()):
            if not future.done():
                continue
            del self.pending[key]
            result, reason = None, None
            try:
                result = future.result()
            except (OSError, ValueError, RuntimeError, TypeError, KeyError) as error:
                reason = str(error) or type(error).__name__
            if result is not None or reason == INVALID_DURATION:
                cache_result = ({k: v for k, v in result.items() if k != 'inference_wall_ms'}
                                if result is not None else None)
                self.results[self.signature(record)] = cache_result, reason
                if len(self.results) > RESULT_CACHE_SIZE:
                    self.results.popitem(last=False)
            if result is not None and self.now() > forecast_deadline(record):
                self.publish(record, reason='expired_after_inference', origin='inference')
            else:
                self.publish(record, result, reason,
                             origin='none' if reason == 'expired_before_inference' else 'inference')
        self.dispatch()
