"""Bounded live-frame validation and laser odometry, without device/control I/O.

Timestamp freshness is based on bounded receipt latency, NOT cross-sensor time
calibration. Any error latches this tracker invalid for the rest of the session.
"""
import json
import math
import time

import numpy as np

from .laser_registration import (BidirectionalConsistencyRejected, LocalizationRejected, InsufficientSurfaces, InsufficientOverlap,
    NumericalConvergenceRejected, POLICIES, register_pair, scan_cloud)
from .laser_sector import beam_mask, mapping_ranges


class LaserTracker:
    MAX_AGE_S = .20

    def __init__(self, metadata, *, resolve_small_cycles=False, scan_count=50, close_revolution=False, keyframes=False,
                 allow_resolution_fallback=False, max_keyframe_scans=0, scan_profile='full', laser_mount=None,
                 registration_profile=None, adaptive_keyframes=False):
        if scan_count not in (50, 600, 9000):
            raise ValueError('Only bounded 50/600/9000-frame sessions are supported')
        self.scan_count = scan_count
        self.close_revolution = close_revolution
        self.first_cloud = None
        self.keyframes = keyframes
        if (type(max_keyframe_scans) is not int or max_keyframe_scans not in (0, 10)
                or (max_keyframe_scans and not keyframes)):
            raise ValueError('Keyframe age must be disabled or ten scans in keyframe mode')
        self.max_keyframe_scans = max_keyframe_scans
        self.key_cloud = None
        self.key_pose = np.eye(3)
        self.key_yaw = 0.
        self.key_index = 0
        expected = dict(type='metadata', model='URG-04LX-UG01', frame='laser_unaligned',
                        count=682, scan_period_s=.1, range_min_m=.02, range_max_m=5.6,
                        starts_motion=False, time_is_synchronized=False)
        if (any(metadata.get(k) != v for k, v in expected.items())
                or not math.isclose(metadata.get('angle_min_rad', 0), -340*2*math.pi/1024, abs_tol=1e-10)
                or not math.isclose(metadata.get('angle_increment_rad', 0), 2*math.pi/1024, abs_tol=1e-10)):
            raise LocalizationRejected('Unexpected laser metadata')
        self.metadata = dict(metadata)
        self.scan_profile = scan_profile
        self.registration_profile = registration_profile or ('front150_relaxed' if scan_profile == 'front150' else 'strict')
        if self.registration_profile not in POLICIES: raise ValueError('Unknown registration profile')
        if self.registration_profile == 'front150_navigation' and scan_profile != 'front150':
            raise ValueError('Navigation registration requires front150 beams')
        if adaptive_keyframes and (self.registration_profile != 'front150_navigation' or not max_keyframe_scans):
            raise ValueError('Adaptive references require bounded front150 navigation keyframes')
        self.adaptive_keyframes = adaptive_keyframes
        self.sparse = False
        # A bounded scheduling backlog can be integrated in order. This is
        # NOT the age allowed for motion: public sample() still requires 200 ms.
        self.processing_age_s = .75 if self.registration_profile == 'front150_navigation' else self.MAX_AGE_S
        self.beams = beam_mask(metadata, laser_mount, scan_profile)
        self.resolve_small_cycles = resolve_small_cycles
        self.allow_resolution_fallback = allow_resolution_fallback
        self.previous = None
        self.previous_row = None
        self.pose = np.eye(3)
        self.yaw = 0.
        self.sequence = -1
        self.error = None
        self.last_result = None

    def update(self, row, now_monotonic, *, select_frames=False):
        if self.error is not None:
            raise LocalizationRejected('Tracker is latched invalid: '+self.error)
        try:
            try:
                return self._update(row, now_monotonic, select_frames)
            except (InsufficientSurfaces, InsufficientOverlap) as exc:
                # Only before a transform is committed. Invalid input, failed
                # consistency, jumps, and a second weak frame still latch.
                if (not select_frames or not self.adaptive_keyframes or self.close_revolution
                        or self.previous is None or 'deferred_index' in self.previous_row):
                    raise
                self.previous_row = dict(sensor_ms=row['sensor_ms'], receive_monotonic_s=row['receive_monotonic_s'],
                    deferred_index=row['index'], reason=type(exc).__name__)
                return None
        except Exception as exc:
            self.error = str(exc)
            self.last_result = None
            raise

    def validate_scan(self, row, now):
        """Check the raw acquisition sequence before matching or using ranges."""
        mono, tick = row.get('receive_monotonic_s'), row.get('sensor_ms')
        previous_index = (self.previous_row or {}).get('deferred_index', self.sequence)
        if (row.get('type') != 'scan' or type(row.get('index')) is not int
                or row['index'] != previous_index+1 or not 0 <= row['index'] < self.scan_count
                or type(tick) is not int or not 0 <= tick < 2**24
                or type(mono) not in (int, float) or not math.isfinite(mono)
                or not math.isfinite(now) or not 0 <= now-mono <= self.processing_age_s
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
        return mono, tick

    def _update(self, row, now, select_frames):
        mono, tick = self.validate_scan(row, now)
        policy = POLICIES[self.registration_profile]
        samples = {}
        deferred = 'deferred_index' in (self.previous_row or {})
        current = scan_cloud(row['ranges_mm'], self.metadata['angle_min_rad'], self.metadata['angle_increment_rad'],
                             beam_mask=self.beams, min_samples=policy.min_samples,
                             sparse_surface_support=policy.sparse_surface_support, stats=samples,
                             sparse_start=self.adaptive_keyframes and
                             (self.first_cloud is None or (select_frames and deferred)))
        # Count independent five-beam patches before the sparse supplement.
        # Hysteresis avoids changing the cadence at every noisy crossing.
        if self.adaptive_keyframes:
            self.sparse = samples['five_beam'] < (56 if self.sparse else 48)
        age_limit = 4 if self.sparse else self.max_keyframe_scans
        if self.first_cloud is None:
            self.first_cloud = self.key_cloud = current
        quality = None
        if self.previous is not None:
            if self.keyframes:
                reanchored = False
                options = dict(resolve_small_cycles=self.resolve_small_cycles,
                    allow_resolution_fallback=self.allow_resolution_fallback, quality_profile=self.registration_profile)
                try:
                    delta, quality = register_pair(current, self.key_cloud,
                        initial=np.linalg.inv(self.key_pose)@self.pose, **options)
                except (BidirectionalConsistencyRejected, NumericalConvergenceRejected) as exc:
                    if self.registration_profile != 'front150_navigation' or self.key_index >= self.sequence:
                        raise
                    if isinstance(exc, NumericalConvergenceRejected) and not self.allow_resolution_fallback:
                        raise
                    # One alternative reference within this fresh frame, before
                    # invalidation. No failed transform, CAN prior, looser gate
                    # or restored stale pose is used. A second failure latches.
                    try:
                        delta, quality = register_pair(current, self.previous, **options)
                    except LocalizationRejected as adjacent_error:
                        raise LocalizationRejected(f'{exc}; adjacent reference also rejected: {adjacent_error}') from adjacent_error
                    details = exc.diagnostics if isinstance(exc, BidirectionalConsistencyRejected) else dict(
                        iterations_per_fit=policy.iterations)
                    quality = dict(quality, reference_fallback=dict(
                        rejection_type=type(exc).__name__,
                        reason=str(exc), rejected_keyframe_index=self.key_index,
                        accepted_reference_index=self.sequence, **details))
                    next_pose = self.pose@delta
                    next_yaw = self.yaw+math.atan2(delta[1, 0], delta[0, 0])
                    reanchored = True
                else:
                    next_pose = self.key_pose@delta
                    next_yaw = self.key_yaw+math.atan2(delta[1, 0], delta[0, 0])
                self.pose, self.yaw = next_pose, next_yaw
                # Refresh only AFTER a successful fit. This bounds reference age
                # at low speed without accepting a rejected pose or a CAN prior.
                aged = age_limit and row['index']-self.key_index >= age_limit
                if reanchored or aged or abs(math.atan2(delta[1, 0], delta[0, 0])) > math.radians(5) or np.linalg.norm(delta[:2, 2]) > .04:
                    self.key_cloud, self.key_pose = current, self.pose.copy()
                    self.key_yaw, self.key_index = self.yaw, row['index']
            else:
                delta, quality = register_pair(current, self.previous,
                                               resolve_small_cycles=self.resolve_small_cycles,
                                               allow_resolution_fallback=self.allow_resolution_fallback, quality_profile=self.registration_profile)
                self.pose = self.pose@delta
                self.yaw += math.atan2(delta[1, 0], delta[0, 0])
        closure = None
        if self.close_revolution and math.radians(355) <= self.yaw <= math.radians(365):
            absolute, closure = register_pair(current, self.first_cloud, initial=self.pose,
                resolve_small_cycles=self.resolve_small_cycles,
                allow_resolution_fallback=self.allow_resolution_fallback, quality_profile=self.registration_profile)
            corrected = 2*math.pi + math.atan2(absolute[1, 0], absolute[0, 0])
            angle_correction = corrected-self.yaw
            position_correction = float(np.linalg.norm(absolute[:2, 2]-self.pose[:2, 2]))
            if abs(angle_correction) > math.radians(5) or position_correction > .06:
                raise LocalizationRejected('Revolution closure disagrees with sequential laser tracking')
            closure = dict(closure, yaw_correction_rad=angle_correction,
                           position_correction_m=position_correction)
            self.pose, self.yaw = absolute, corrected
            if self.keyframes:
                self.key_cloud, self.key_pose = current, self.pose.copy()
                self.key_yaw, self.key_index = self.yaw, row['index']
        self.previous = current
        self.previous_row = dict(sensor_ms=tick, receive_monotonic_s=mono)
        self.sequence = row['index']
        self.last_result = dict(sequence=self.sequence, receive_monotonic_s=mono,
            receive_wall_s=row.get('receive_wall_s'),
            xy_m=self.pose[:2, 2].tolist(), yaw_rad=self.yaw, matched=self.sequence > 0,
            coordinate_frame='laser_unaligned', time_is_synchronized=False,
            diagnostic_only=True, navigation_ready=False, quality=quality, loop_closure=closure,
            scan_profile=self.scan_profile, selected_beams=int(self.beams.sum()), surface_samples=samples,
            registration_profile=self.registration_profile,
            keyframe_index=self.key_index if self.keyframes else None)
        if self.adaptive_keyframes:
            self.last_result['keyframe_age_limit'] = age_limit
        return self.processing_sample(now)

    def sample(self, now_monotonic):
        return self._sample(now_monotonic, self.MAX_AGE_S)

    def processing_sample(self, now_monotonic):
        return self._sample(now_monotonic, self.processing_age_s)

    def _sample(self, now_monotonic, max_age):
        if self.error is not None or self.last_result is None:
            raise LocalizationRejected('No valid tracked laser pose')
        if (not math.isfinite(now_monotonic)
                or not 0 <= now_monotonic-self.last_result['receive_monotonic_s'] <= max_age):
            self.error = 'Laser pose expired or clock changed'
            self.last_result = None
            raise LocalizationRejected(self.error)
        # JSON-compatible independent output; consumers cannot mutate tracker state.
        import copy
        return copy.deepcopy(self.last_result)


class LiveLaserStream:
    """Incremental finite JSONL consumer. Blocking/device I/O belongs to caller."""
    def __init__(self, clock=time.monotonic, *, resolve_small_cycles=False, scan_count=50, close_revolution=False, keyframes=False,
                 allow_resolution_fallback=False, max_keyframe_scans=0, scan_profile='full', laser_mount=None,
                 registration_profile=None, adaptive_keyframes=False, collision_only=False,
                 select_frames=False):
        if scan_count not in (50, 600, 9000): raise ValueError('Invalid finite scan count')
        if collision_only and (scan_count != 9000 or scan_profile != 'front150' or adaptive_keyframes):
            raise ValueError('Raw collision scans require a separate front150 navigation session')
        self.collision_only = collision_only
        if select_frames and (collision_only or scan_profile != 'front150'
                              or registration_profile != 'front150_navigation' or not keyframes):
            raise ValueError('Laser frame selection needs front150 navigation keyframes')
        self.select_frames = select_frames
        self.selected_ranges = None
        self.skipped = []
        self.pending = False
        self.scan_count, self.close_revolution = scan_count, close_revolution
        self.keyframes = keyframes
        self.max_keyframe_scans = max_keyframe_scans
        self.scan_profile, self.laser_mount = scan_profile, laser_mount
        self.registration_profile = registration_profile
        self.adaptive_keyframes = adaptive_keyframes
        self.clock = clock
        self.resolve_small_cycles = resolve_small_cycles
        self.allow_resolution_fallback = allow_resolution_fallback
        self.buffer = bytearray()
        self.total_bytes = 0
        self.tracker = None
        self.records = []
        self.summary = None
        self.error = None

    def _select(self, row, now):
        """Keep the measured scan sequence separate from the last pose index."""
        tracker = self.tracker
        mono, tick = tracker.validate_scan(row, now)
        ranges, valid = mapping_ranges(row['ranges_mm'], tracker.metadata, self.laser_mount)
        if valid.sum() < 40:
            raise LocalizationRejected('Insufficient front-sector collision returns')
        ranges[~valid] = np.nan
        if self.selected_ranges is not None:
            last = self.records[-1]
            dt = mono-last['receive_monotonic_s']
            # Sudden close foreground over a large sector can dominate ICP.
            # Never match it, and never count a deferred scan as a pose.
            changed = (self.selected_ranges-ranges > .25) & (ranges < 1.25)
            reason = ('foreground' if changed.sum() > .12*tracker.beams.sum()
                      else 'cadence' if dt < .075 else None)
            if self.pending and (reason or dt > .25):
                raise LocalizationRejected('Laser selection exceeded one scan or 250 ms')
            if reason:
                self.skipped.append(dict(index=row['index'], reason=reason))
                tracker.previous_row = dict(sensor_ms=tick, receive_monotonic_s=mono, deferred_index=row['index'])
                self.pending = True
                return False
        self.candidate_ranges = ranges
        return True

    def feed(self, block):
        if self.error is not None:
            raise LocalizationRejected('Stream is latched invalid: '+self.error)
        try:
            self.total_bytes += len(block)
            if self.total_bytes > 20_000*self.scan_count:
                raise LocalizationRejected('Finite laser stream exceeded size limit')
            self.buffer.extend(block)
            while b'\n' in self.buffer:
                raw, _, remaining = self.buffer.partition(b'\n')
                self.buffer = bytearray(remaining)
                row = json.loads(raw)
                if self.summary is not None:
                    raise LocalizationRejected('Data after laser summary')
                if self.tracker is None:
                    self.tracker = LaserTracker(row, resolve_small_cycles=self.resolve_small_cycles,
                        scan_count=self.scan_count, close_revolution=self.close_revolution, keyframes=self.keyframes,
                        allow_resolution_fallback=self.allow_resolution_fallback,
                        max_keyframe_scans=self.max_keyframe_scans,
                        scan_profile=self.scan_profile, laser_mount=self.laser_mount,
                        registration_profile=self.registration_profile, adaptive_keyframes=self.adaptive_keyframes)
                elif row.get('type') == 'scan':
                    start = self.clock()
                    if self.collision_only:
                        # No ICP seed, identity pose, or registration result. Only
                        # the acquisition sequence advances. The camera owns pose.
                        mono, tick = self.tracker.validate_scan(row, start)
                        _, valid = mapping_ranges(row['ranges_mm'], self.tracker.metadata, self.laser_mount)
                        wall = row.get('receive_wall_s')
                        if (not isinstance(wall, (int, float)) or not math.isfinite(wall)
                                or wall <= 0 or valid.sum() < 40):
                            raise LocalizationRejected('Invalid collision scan time or insufficient returns')
                        self.tracker.sequence = row['index']
                        self.tracker.previous_row = dict(sensor_ms=tick, receive_monotonic_s=mono)
                        continue
                    if self.select_frames and not self._select(row, start):
                        continue
                    if self.tracker.update(row, start, select_frames=self.select_frames) is None:
                        self.skipped.append(dict(index=row['index'], reason=self.tracker.previous_row['reason']))
                        self.pending = True
                        continue
                    if self.select_frames:
                        self.selected_ranges = self.candidate_ranges
                    self.pending = False
                    end = self.clock()
                    if end < start:
                        raise LocalizationRejected('Monotonic clock regressed during registration')
                    result = self.tracker.processing_sample(end)  # Includes computation latency.
                    result.update(processing_seconds=end-start,
                                  receipt_to_result_seconds=end-row['receive_monotonic_s'])
                    self.records.append(result)
                elif row.get('type') == 'summary':
                    if (self.tracker.sequence != self.scan_count-1 or row.get('completed') is not True
                            or row.get('scans') != self.scan_count or row.get('sensor_idle') is not True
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
        if self.tracker is not None and 0 <= self.tracker.sequence < self.scan_count-1:
            try:
                self.tracker.sample(self.clock())
            except Exception as exc:
                self.error = str(exc)
                raise

    def finish(self):
        if (self.error is not None or self.buffer or self.summary is None
                or len(self.records)+len(self.skipped) != (0 if self.collision_only else self.scan_count)):
            raise LocalizationRejected('Live laser stream did not finish cleanly')
