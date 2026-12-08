"""Bounded live-frame validation and laser odometry, without device/control I/O.

Timestamp freshness is based on bounded receipt latency, NOT cross-sensor time
calibration. Any error latches this tracker invalid for the rest of the session.
"""
import math

import numpy as np

from .laser_registration import LocalizationRejected, register_pair, scan_cloud


class LaserTracker:
    MAX_AGE_S = .20

    def __init__(self, metadata):
        expected = dict(type='metadata', model='URG-04LX-UG01', frame='laser_unaligned',
                        count=682, scan_period_s=.1, range_min_m=.02, range_max_m=5.6,
                        starts_motion=False, time_is_synchronized=False)
        if (any(metadata.get(k) != v for k, v in expected.items())
                or not math.isclose(metadata.get('angle_min_rad', 0), -340*2*math.pi/1024, abs_tol=1e-10)
                or not math.isclose(metadata.get('angle_increment_rad', 0), 2*math.pi/1024, abs_tol=1e-10)):
            raise LocalizationRejected('Unexpected laser metadata')
        self.metadata = dict(metadata)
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
            raise LocalizationRejected('Missing, stale or invalid live laser frame')
        if self.previous_row is not None:
            old = self.previous_row
            sensor_dt = ((tick-old['sensor_ms']) % 2**24)/1000
            host_dt = mono-old['receive_monotonic_s']
            if not .05 <= sensor_dt <= .25 or not 0 < host_dt <= .25 or abs(host_dt-sensor_dt) > .10:
                raise LocalizationRejected('Laser time discontinuity or queued stream')
        current = scan_cloud(row['ranges_mm'], self.metadata['angle_min_rad'], self.metadata['angle_increment_rad'])
        quality = None
        if self.previous is not None:
            delta, quality = register_pair(current, self.previous)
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
