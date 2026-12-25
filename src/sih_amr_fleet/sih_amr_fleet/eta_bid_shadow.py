"""Observe candidate ETAs and first BID messages without feeding scores to CBBA."""

from collections import Counter, defaultdict, deque
import math
import time

from .eta_observer import TRAFFIC_WINDOW_S, build_features


SCHEMA = 'final_v1_bid_live_proxy_1'
POSE_MAX_AGE_S = 1.0
MAX_SHADOW_PENDING = 16


class EtaBidShadow:
    def __init__(self, emit, now, observer, robot_ids):
        self.emit = emit
        self.now = now
        self.observer = observer
        self.robot_ids = tuple(robot_ids)
        self.poses = defaultdict(lambda: deque(maxlen=32))
        self.traffic = deque(maxlen=4096)
        self.tasks = {}
        self.ambiguous_tasks = set()
        self.predictions = {}
        self.pending = {}
        self.bids = {}
        self.paired = set()
        self.clock_epoch = 0
        self.last_clock = None
        self.counts = Counter()

    def check_clock(self):
        now = self.now()
        if self.last_clock is not None and now < self.last_clock:
            self.flush('clock_reset')
            self.clock_epoch += 1
            self.poses.clear()
            self.traffic.clear()
            self.tasks.clear()
            self.ambiguous_tasks.clear()
            self.predictions.clear()
            self.bids.clear()
            self.paired.clear()
        self.last_clock = now
        return now

    def remember_pose(self, robot_id, stamp, position, valid):
        self.check_clock()
        if robot_id in self.robot_ids and math.isfinite(stamp):
            self.poses[robot_id].append((stamp, position, valid, time.time_ns()))

    def remember_corridor(self, robot_id, stamp):
        self.check_clock()
        if robot_id in self.robot_ids and math.isfinite(stamp):
            self.traffic.append((stamp, robot_id, time.time_ns()))

    def observe_task(self, task_id, source, task_stamp, pickup, dropoff):
        cutoff = self.check_clock()
        if not task_id:
            return
        if task_id in self.tasks:
            if self.tasks[task_id] != source and task_id not in self.ambiguous_tasks:
                self.ambiguous_tasks.add(task_id)
                self.emit({'event_type': 'eta_shadow_task_ambiguous',
                           'task_id': task_id, 'clock_epoch': self.clock_epoch})
            return
        self.tasks[task_id] = source
        traffic_samples = [sample for sample in self.traffic if cutoff - TRAFFIC_WINDOW_S <= sample[0] <= cutoff]
        traffic = [peer for _, peer, _ in traffic_samples]
        latest_traffic = max(traffic_samples, key=lambda sample: sample[0], default=None)
        snapshot_wall_ns = time.time_ns()
        for robot_id in self.robot_ids:
            key = task_id, robot_id
            record = {
                'task_id': task_id, 'robot_id': robot_id, 'clock_epoch': self.clock_epoch,
                'task_source_robot_id': source[0], 'task_source_session_id': source[1],
                'task_source_seq': source[2], 'task_source_sim_s': task_stamp,
                'snapshot_sim_s': cutoff, 'snapshot_wall_ns': snapshot_wall_ns,
                'feature_version': SCHEMA, 'traffic_window_s': TRAFFIC_WINDOW_S,
                'traffic_messages': len(traffic),
                'traffic_status': 'events_observed' if traffic else 'no_events_observed',
                'traffic_latest_source_sim_s': latest_traffic[0] if latest_traffic else None,
                'traffic_latest_received_wall_ns': latest_traffic[2] if latest_traffic else None,
                'training_feature_parity': False,
            }
            self.counts['candidates'] += 1
            self.counts['candidates_with_traffic'] += bool(traffic)
            pose = max(
                (sample for sample in self.poses.get(robot_id, ()) if sample[0] <= cutoff),
                key=lambda sample: sample[0], default=None,
            )
            if not all(math.isfinite(v) for v in (*pickup, *dropoff, task_stamp)) or task_stamp > cutoff:
                self._publish(key, record, 'task_geometry_unavailable')
            elif pose is None or not pose[2] or cutoff - pose[0] > POSE_MAX_AGE_S or not all(map(math.isfinite, pose[1])):
                self._publish(key, record, 'candidate_pose_unavailable')
            else:
                approach_m = math.dist(pose[1], pickup)
                features = build_features(pickup, dropoff, robot_id, self.observer.fleet_size, traffic)
                features['static_path_length_m'] = round(features['static_path_length_m'] + approach_m, 2)
                record.update(
                    features=features, pose_source_sim_s=pose[0],
                    pose_received_wall_ns=pose[3], approach_proxy_m=approach_m,
                )
                self.counts['candidates_with_inputs'] += 1
                if self.observer.worker is None:
                    self._publish(key, record, 'model_worker_unavailable')
                elif len(self.pending) >= MAX_SHADOW_PENDING:
                    self._publish(key, record, 'model_queue_full')
                else:
                    future = self.observer.executor.submit(self._predict, features)
                    self.pending[key] = record, future

    def _predict(self, features):
        result = self.observer.worker.predict(features)
        return result, self.now(), time.time_ns()

    def observe_bid(self, task_id, robot_id, session_id, epoch, stamp, score):
        self.check_clock()
        key = task_id, robot_id, session_id, epoch
        if robot_id not in self.robot_ids or key in self.bids:
            return
        self.bids[key] = {
            'task_id': task_id, 'robot_id': robot_id, 'bidder_session_id': session_id,
            'clock_epoch': self.clock_epoch, 'auction_epoch': epoch,
            'bid_source_sim_s': stamp, 'bid_observed_wall_ns': time.time_ns(),
            'bid_score': score if math.isfinite(score) else None,
        }
        self.counts['first_bids'] += 1
        self.emit({'event_type': 'eta_shadow_first_bid', **self.bids[key]})
        self._pair(key)

    def _publish(self, key, record, reason=None, result=None):
        if result is not None:
            prediction, ready_sim, ready_wall = result
            record.update(prediction, ready_sim_s=ready_sim, ready_wall_ns=ready_wall)
        record['prediction_status'] = 'model' if result is not None else 'unavailable'
        if reason:
            record['prediction_reason'] = reason
        self.predictions[key] = record
        self.counts['usable_predictions'] += result is not None
        self.emit({'event_type': 'eta_shadow_prediction', **record})
        for bid_key in self.bids:
            if bid_key[:2] == key:
                self._pair(bid_key)

    def _pair(self, bid_key, final=False):
        if bid_key in self.paired:
            return
        prediction = self.predictions.get(bid_key[:2])
        if prediction is None and not final:
            return
        bid = self.bids[bid_key]
        if bid['task_id'] in self.ambiguous_tasks:
            timing = 'ambiguous_task_id'
        elif prediction is None:
            timing = 'snapshot_missing'
        elif prediction['prediction_status'] != 'model':
            timing = 'prediction_unavailable'
        elif prediction['ready_sim_s'] > bid['bid_source_sim_s']:
            timing = 'after_bid_sim'
        elif prediction['ready_wall_ns'] > bid['bid_observed_wall_ns']:
            timing = 'after_bid_observed'
        elif prediction['ready_sim_s'] == bid['bid_source_sim_s']:
            timing = 'same_sim_tick_unproven'
        else:
            timing = 'before_bid_sim'
        self.paired.add(bid_key)
        self.counts[timing] += 1
        self.emit({
            'event_type': 'eta_shadow_bid_comparison', **bid, 'timing': timing,
            'prediction_status': prediction['prediction_status'] if prediction else 'unavailable',
            'prediction_ready_sim_s': prediction.get('ready_sim_s') if prediction else None,
            'predicted_travel_time_s': prediction.get('predicted_travel_time_s') if prediction else None,
            'received_at_bidder_verified': False,
        })

    def drain(self):
        for key, (record, future) in list(self.pending.items()):
            if not future.done():
                continue
            del self.pending[key]
            try:
                result = future.result()
            except (OSError, ValueError, RuntimeError, TypeError, KeyError) as error:
                self._publish(key, record, str(error) or type(error).__name__)
            else:
                self._publish(key, record, result=result)

    def flush(self, reason='run_ended_before_inference'):
        self.drain()
        for key, (record, future) in self.pending.items():
            future.cancel()
            self._publish(key, record, reason)
        self.pending.clear()
        for bid_key in self.bids:
            self._pair(bid_key, final=True)

    def close(self):
        self.flush()
        self.emit({'event_type': 'eta_shadow_summary', 'feature_version': SCHEMA, **self.counts})
