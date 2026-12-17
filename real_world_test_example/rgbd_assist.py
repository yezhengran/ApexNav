"""Sparse-view body-motion aid downstream of independent laser tracking.

No occupancy grid, laser returns, CAN, or control inputs. Never propagate a
camera-only pose. All times in this module are wall seconds, not sensor ticks.
"""
from collections import deque
from dataclasses import dataclass
from itertools import pairwise
import math

import cv2
import numpy as np

from .laser_registration import transform
from .rgbd_odometry import Features, RgbdRejected, extrinsic, register_features


@dataclass(frozen=True)
class VisualMotion:
    start: float
    end: float
    xy: tuple
    yaw: float
    inliers: int


class CameraMotion:
    """Estimate independent adjacent body increments, including the camera lever arm."""
    def __init__(self, mount):
        self.ex = extrinsic(mount)
        self.inverse = np.linalg.inv(self.ex)
        self.previous = None

    def update(self, frame):
        try:
            current = Features(frame)
        except (RgbdRejected, cv2.error):
            self.previous = None
            return None
        previous, self.previous = self.previous, current
        if previous is None:
            return None
        old = previous.frame
        start, end = old['depth_stamp'], frame['depth_stamp']
        dt = end-start
        if (old['session_id'] != frame['session_id'] or old['frame_number'] >= frame['frame_number']
                or not 0 < dt <= .5):
            return None
        try:
            delta, quality = register_features(previous, current)
        except (RgbdRejected, cv2.error, np.linalg.LinAlgError):
            return None
        body = self.ex @ delta @ self.inverse
        yaw = math.atan2(body[1, 0], body[0, 0])
        if (not np.isfinite(body).all() or body[2, 2] < math.cos(math.radians(2))
                or abs(body[2, 3]) > .02 or np.linalg.norm(body[:2, 3]) > .15*dt+.02
                or abs(yaw) > .4*dt+math.radians(1)):
            return None
        return VisualMotion(start, end, tuple(body[:2, 3]), yaw, quality['inliers'])


class SparsePoseAssist:
    """Blend independent, same-interval increments only when laser support is low.

    History always contains untouched laser coordinates. A rejected laser scan
    never reaches this stage. The resulting pose is never fed back to ICP.
    """
    WEIGHT = .30
    SPARSE_BELOW = 48

    def __init__(self):
        self.history = deque(maxlen=12)
        self.consumed_until = -math.inf
        self.offset = np.zeros(3)

    def _at(self, stamp):
        for (ta, a, _), (tb, b, _) in pairwise(self.history):
            if ta <= stamp <= tb:
                return a + (b-a)*((stamp-ta)/(tb-ta))  # Laser yaw is unwrapped.
        return None

    def _correction(self, sample, stamp):
        if sample is None or sample.end <= self.consumed_until or sample.end > stamp:
            return None
        if not math.isfinite(sample.end):
            return None
        overlap = sample.start < self.consumed_until
        self.consumed_until = sample.end
        if (overlap or not 0 < sample.end-sample.start <= .5 or not 0 <= stamp-sample.end <= .35
                or sample.inliers < 40 or not np.isfinite([*sample.xy, sample.yaw]).all()):
            return None
        a, b = self._at(sample.start), self._at(sample.end)
        if a is None or b is None:
            return None
        if not any(sparse and sample.start < ts <= sample.end for ts, _, sparse in self.history):
            return None
        # Compare motion in base_link at the first exposure, not 3D scene
        # points at different sensor heights. Keep laser as the majority.
        rotation = transform(0., 0., a[2])[:2, :2]
        residual = rotation @ sample.xy - (b[:2]-a[:2])
        dyaw = sample.yaw - (b[2]-a[2])
        if np.linalg.norm(residual) > .03 or abs(dyaw) > math.radians(1.5):
            return None
        step = self.WEIGHT * np.r_[residual, dyaw]
        step[:2] *= .004 / max(.004, np.linalg.norm(step[:2]))
        step[2] = np.clip(step[2], -math.radians(.2), math.radians(.2))
        return step

    def update(self, pose, sample):
        stamp = pose['receive_wall_s']
        raw = np.array([*pose['xy_m'], pose['yaw_rad']], dtype=float)
        if (pose.get('source') != 'lidar' or pose.get('state') != 'tracking'
                or pose.get('scan_profile') != 'front150' or not np.isfinite(raw).all()
                or not math.isfinite(stamp) or (self.history and not pose['matched'])):
            raise ValueError('Expected a tracked front150 body pose')
        if self.history:
            last_stamp, last, _ = self.history[-1]
            if not 0 < stamp-last_stamp <= .25:
                raise ValueError('Laser wall-clock discontinuity')
            # Carry the corrected heading through subsequent measured travel.
            rotation = transform(0., 0., self.offset[2])[:2, :2]
            self.offset[:2] += (rotation - np.eye(2)) @ (raw[:2]-last[:2])
        sparse = pose['surface_samples']['five_beam'] < self.SPARSE_BELOW
        self.history.append((stamp, raw, sparse))
        step = self._correction(sample, stamp) if pose['matched'] else None
        if step is not None:
            before = self.offset.copy()
            self.offset += step
        self.offset[:2] *= .04 / max(.04, np.linalg.norm(self.offset[:2]))
        self.offset[2] = np.clip(self.offset[2], -math.radians(2), math.radians(2))
        if step is not None:
            step = self.offset - before  # Record only the correction left after the cumulative caps.
        x, y, yaw = (raw+self.offset).tolist()
        axle = transform(x, y, yaw) @ [*pose['drive_axle_offset_m'], 1.]
        return dict(pose, xy_m=[x, y], yaw_rad=yaw, drive_axle_world_xy_m=axle[:2].tolist(),
                    localization_mode='lidar_rgbd_assist', lidar_xy_yaw=raw.tolist(),
                    rgbd_assist=None if step is None else dict(start=sample.start, end=sample.end,
                        inliers=sample.inliers, correction_xy_yaw=step.tolist()))
