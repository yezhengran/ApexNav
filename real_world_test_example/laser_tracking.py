"""Bounded live-frame validation and laser odometry, without device/control I/O.

Timestamp freshness is based on bounded receipt latency, NOT cross-sensor time
calibration. Any error latches this tracker invalid for the rest of the session.
"""
import json
import math
import time

import numpy as np

from .laser_registration import LocalizationRejected, register_pair, scan_cloud


class LaserTracker:
    MAX_AGE_S = .20

    def __init__(self, metadata, *, resolve_small_cycles=False):
        expected = dict(type='metadata', model='URG-04LX-UG01', frame='laser_unaligned',
                        count=682, scan_period_s=.1, range_min_m=.02, range_max_m=5.6,
                        starts_motion=False, time_is_synchronized=False)
        if (any(metadata.get(k) != v for k, v in expected.items())
                or not math.isclose(metadata.get('angle_min_rad', 0), -340*2*math.pi/1024, abs_tol=1e-10)
                or not math.isclose(metadata.get('angle_increment_rad', 0), 2*math.pi/1024, abs_tol=1e-10)):
            raise LocalizationRejected('Unexpected laser metadata')
        self.metadata = dict(metadata)
        self.resolve_small_cycles = resolve_small_cycles
        self.previous = None
        self.previous_row = None
        self.pose = np.eye(3)
        self.yaw = 0.
        self.sequence = -1
        self.error = None
        self.last_result = None

    def update(self, row, now_monotonic):
        if self.error is not None:
            raise LocalizationRejected('Tracker is latched invalid: '+self.error)
        try:
            return self._update(row, now_monotonic)
        except Exception as exc:
            self.error = str(exc)
            self.last_result = None
            raise

    def _update(self, row, now):
        mono, tick = row.get('receive_monotonic_s'), row.get('sensor_ms')
        if (row.get('type') != 'scan' or type(row.get('index')) is not int
                or row['index'] != self.sequence+1 or not 0 <= row['index'] < 50
                or type(tick) is not int or not 0 <= tick < 2**24
                or type(mono) not in (int, float) or not math.isfinite(mono)
                or not math.isfinite(now) or not 0 <= now-mono <= self.MAX_AGE_S
                or len(row.get('ranges_mm', [])) != 682):
            age = now-mono if type(mono) in (int, float) else None
            raise LocalizationRejected('Missing, stale or invalid live laser frame: '
                                       f'index={row.get("index")!r}, receipt_age_s={age!r}')
        if self.previous_row is not None:
            old = self.previous_row
            sensor_dt = ((tick-old['sensor_ms']) % 2**24)/1000
            host_dt = mono-old['receive_monotonic_s']
            if not .05 <= sensor_dt <= .25 or not 0 < host_dt <= .25 or abs(host_dt-sensor_dt) > .10:
                raise LocalizationRejected('Laser time discontinuity or queued stream')
        current = scan_cloud(row['ranges_mm'], self.metadata['angle_min_rad'], self.metadata['angle_increment_rad'])
        quality = None
        if self.previous is not None:
            delta, quality = register_pair(current, self.previous,
                                           resolve_small_cycles=self.resolve_small_cycles)
            self.pose = self.pose@delta
            self.yaw += math.atan2(delta[1, 0], delta[0, 0])
        self.previous = current
        self.previous_row = dict(sensor_ms=tick, receive_monotonic_s=mono)
        self.sequence = row['index']
        self.last_result = dict(sequence=self.sequence, receive_monotonic_s=mono,
            xy_m=self.pose[:2, 2].tolist(), yaw_rad=self.yaw, matched=self.sequence > 0,
            coordinate_frame='laser_unaligned', time_is_synchronized=False,
            diagnostic_only=True, navigation_ready=False, quality=quality)
        return self.sample(now)

    def sample(self, now_monotonic):
        if self.error is not None or self.last_result is None:
            raise LocalizationRejected('No valid tracked laser pose')
        if (not math.isfinite(now_monotonic)
                or not 0 <= now_monotonic-self.last_result['receive_monotonic_s'] <= self.MAX_AGE_S):
            self.error = 'Laser pose expired or clock changed'
            self.last_result = None
            raise LocalizationRejected(self.error)
        # JSON-compatible independent output; consumers cannot mutate tracker state.
        import copy
        return copy.deepcopy(self.last_result)


class LiveLaserStream:
    """Incremental finite JSONL consumer. Blocking/device I/O belongs to caller."""
    def __init__(self, clock=time.monotonic, *, resolve_small_cycles=False):
        self.clock = clock
        self.resolve_small_cycles = resolve_small_cycles
        self.buffer = bytearray()
        self.total_bytes = 0
        self.tracker = None
        self.records = []
        self.summary = None
        self.error = None

    def feed(self, block):
        if self.error is not None:
            raise LocalizationRejected('Stream is latched invalid: '+self.error)
        try:
            self.total_bytes += len(block)
            if self.total_bytes > 1_000_000:
                raise LocalizationRejected('Finite laser stream exceeded size limit')
            self.buffer.extend(block)
            while b'\n' in self.buffer:
                raw, _, remaining = self.buffer.partition(b'\n')
                self.buffer = bytearray(remaining)
                row = json.loads(raw)
                if self.summary is not None:
                    raise LocalizationRejected('Data after laser summary')
                if self.tracker is None:
                    self.tracker = LaserTracker(row, resolve_small_cycles=self.resolve_small_cycles)
                elif row.get('type') == 'scan':
                    start = self.clock()
                    self.tracker.update(row, start)
                    end = self.clock()
                    if end < start:
                        raise LocalizationRejected('Monotonic clock regressed during registration')
                    result = self.tracker.sample(end)  # Includes computation latency.
                    result.update(processing_seconds=end-start,
                                  receipt_to_result_seconds=end-row['receive_monotonic_s'])
                    self.records.append(result)
                elif row.get('type') == 'summary':
                    if (self.tracker.sequence != 49 or row.get('completed') is not True
                            or row.get('scans') != 50 or row.get('sensor_idle') is not True
                            or row.get('stop_acknowledged') is not True or row.get('signal') != 0
                            or row.get('starts_motion') is not False or row.get('error') is not None):
                        raise LocalizationRejected('Incomplete live tracking or unverified laser stop')
                    self.summary = row
                else:
                    raise LocalizationRejected('Unexpected live laser record')
        except Exception as exc:
            self.error = str(exc)
            raise

    def check_fresh(self):
        if self.error is not None:
            raise LocalizationRejected('Stream is latched invalid: '+self.error)
        # After the fixed final scan, the producer performs QT/II instead of
        # producing more poses. No control consumer may use this as a heartbeat.
        if self.tracker is not None and 0 <= self.tracker.sequence < 49:
            try:
                self.tracker.sample(self.clock())
            except Exception as exc:
                self.error = str(exc)
                raise

    def finish(self):
        if self.error is not None or self.buffer or self.summary is None or len(self.records) != 50:
            raise LocalizationRejected('Live laser stream did not finish cleanly')
