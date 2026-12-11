"""Geometry/time validation for real sensors, without ROS or hardware access."""
from collections import deque
from dataclasses import dataclass
import io
import math

import numpy as np
from .target_perception import quaternion_matrix, mask_points


@dataclass(frozen=True)
class CameraMount:
    translation: np.ndarray
    quaternion: np.ndarray
    diagnostic_only: bool

    @classmethod
    def from_dict(cls, data, allow_diagnostic=False):
        if data.get('parent_frame') != 'base_link' or data.get('child_frame') != 'camera_color_optical_frame':
            raise ValueError('Mount must map color optical coordinates into base_link')
        diagnostic = data.get('diagnostic_only')
        if type(diagnostic) is not bool or (diagnostic and not allow_diagnostic):
            raise ValueError('Diagnostic mount requires explicit --allow-diagnostic-calibration')
        t, q = np.asarray(data['translation_m'], float), np.asarray(data['quaternion_xyzw'], float)
        r = quaternion_matrix(q)
        if t.shape != (3,) or not np.isfinite(t).all() or np.linalg.norm(t)>2 or not .1<t[2]<1.8:
            raise ValueError('Invalid measured camera translation in metres')
        if not isinstance(data.get('source'), str) or not data['source'].strip():
            raise ValueError('Mount source is required')
        return cls(t, q/np.linalg.norm(q), diagnostic)

    def world_pose(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        base = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        translation = base@self.translation + [x, y, 0.]
        # Hamilton product: q_world_base * q_base_optical.
        qx, qy, qz, qw = self.quaternion
        sh, ch = math.sin(yaw/2), math.cos(yaw/2)
        quaternion = np.array([ch*qx-sh*qy, ch*qy+sh*qx, ch*qz+sh*qw, ch*qw-sh*qz])
        return translation, quaternion


class SnapshotTimingError(ValueError):
    """A structurally valid pair that must not be used for perception or control."""
    def __init__(self, rgb_age, depth_age, skew, number):
        self.diagnostics = dict(rgb_age_s=rgb_age, depth_age_s=depth_age,
                                rgb_depth_skew_s=skew, frame_number=number)
        super().__init__(f'RGB-D timing rejected: rgb_age={rgb_age:.6f}s, '
            f'depth_age={depth_age:.6f}s, skew={skew:.6f}s, frame={number}')


def read_snapshot(payload, now):
    with np.load(io.BytesIO(payload), allow_pickle=False) as data:
        if int(data['schema_version']) != 2 or str(data['clock_domain']) != 'global_time':
            raise ValueError('Snapshot requires camera global timestamps, not preview receipt time')
        rgb, depth = data['rgb'].copy(), data['depth'].copy()
        k, distortion = np.asarray(data['intrinsic'], float).reshape(3, 3), data['distortion'].copy()
        stamp, depth_stamp = float(data['rgb_stamp']), float(data['depth_stamp'])
        number, session = int(data['frame_number']), str(data['session_id'])
    if (rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3
            or depth.dtype != np.float32 or depth.shape != rgb.shape[:2]
            or not 0<=number or not session or not math.isfinite(stamp)
            or not math.isfinite(depth_stamp) or not math.isfinite(now)):
        raise ValueError('Invalid RGB-D structure or timestamp')
    mask_points(depth, np.zeros(depth.shape, bool), k, np.eye(3), [0., 0., 0.])
    if distortion.shape != (5,) or not np.isfinite(distortion).all():
        raise ValueError('Invalid color camera distortion')
    if not 0 <= now-stamp <= .5 or not 0 <= now-depth_stamp <= .5 or abs(stamp-depth_stamp) > .04:
        raise SnapshotTimingError(now-stamp, now-depth_stamp, abs(stamp-depth_stamp), number)
    return dict(rgb=rgb, depth=depth, intrinsic=k, distortion=distortion,
                stamp=stamp, depth_stamp=depth_stamp, frame_number=number, session_id=session)


def delta32(value, origin):
    return (value-origin+2**31) % 2**32-2**31


class WheelOdometry:
    """Local dead reckoning: average wheel distance + reported angular velocity.

    The first sample defines an arbitrary local origin. This is not SLAM or
    externally corrected global localization. Reject gaps instead of guessing.
    """
    def __init__(self):
        self.history = deque(maxlen=500)
        self.previous = None

    def update(self, stamp, wheels, angular, *, integrated_yaw=None):
        if (len(wheels) != 2 or any(type(v) is not int or not -2**31<=v<2**31 for v in wheels)
                or not math.isfinite(stamp) or not math.isfinite(angular) or abs(angular)>.8
                or (integrated_yaw is not None and not math.isfinite(integrated_yaw))):
            raise ValueError('Invalid wheel/angular feedback')
        x, y, yaw, linear = 0., 0., 0., 0.
        if self.previous is not None:
            then, old_wheels, old_angular = self.previous
            dt = stamp-then
            if not 0<dt<=.25:
                raise ValueError('Wheel feedback gap or non-increasing timestamp')
            increments = [delta32(v, o)/1000 for v, o in zip(wheels, old_wheels)]
            if any(abs(v)>.5*dt+.005 for v in increments):
                raise ValueError('Wheel odometry jump')
            _, x, y, yaw, _, _ = self.history[-1]
            distance = sum(increments)/2
            delta_yaw = ((angular+old_angular)*.5*dt if integrated_yaw is None
                         else integrated_yaw-yaw)
            if abs(delta_yaw) > .8*dt+1e-9:
                raise ValueError('Integrated angular feedback jump')
            x += distance*math.cos(yaw+delta_yaw/2)
            y += distance*math.sin(yaw+delta_yaw/2)
            yaw += delta_yaw
            linear = distance/dt
        sample = (stamp, x, y, yaw, linear, angular)
        self.history.append(sample)
        self.previous = stamp, list(wheels), angular
        return sample

    def at(self, stamp):
        if not self.history or not self.history[0][0]<=stamp<=self.history[-1][0]:
            raise ValueError('Camera exposure outside odometry history; no extrapolation')
        for a, b in zip(self.history, list(self.history)[1:]):
            if a[0]<=stamp<=b[0]:
                f = (stamp-a[0])/(b[0]-a[0])
                return (stamp, *(a[i]+f*(b[i]-a[i]) for i in range(1, 6)))
        return self.history[-1]


class TimeAlignedOdometry:
    """Integrate every 0x221 at its kernel timestamp, then sample at 0x311.

    Wheel packets wait for the next angular packet, avoiding held-rate aliasing
    and extrapolation. Heading is reported chassis yaw; wheel differences are
    not used to correct it. The first covered wheel packet defines local zero.
    """
    def __init__(self):
        self.rates = deque(maxlen=500)  # stamp, angular velocity, integral
        self.pending = deque()
        self.wheels = WheelOdometry()
        self.origin_yaw = None
        self.previous_wheel_stamp = None

    @property
    def history(self):
        return self.wheels.history

    def at(self, stamp):
        return self.wheels.at(stamp)

    def update_angular(self, stamp, angular):
        if not math.isfinite(stamp) or not math.isfinite(angular) or abs(angular) > .8:
            raise ValueError('Invalid angular feedback')
        integral = 0.
        if self.rates:
            then, previous, integral = self.rates[-1]
            if not 0 < stamp-then <= .25:
                raise ValueError('Angular feedback gap or non-increasing timestamp')
            integral += (previous+angular)*(stamp-then)/2
        self.rates.append((stamp, angular, integral))
        self._drain()

    def update_wheels(self, stamp, wheels):
        if (not math.isfinite(stamp) or len(wheels) != 2
                or any(type(v) is not int or not -2**31<=v<2**31 for v in wheels)):
            raise ValueError('Invalid wheel feedback')
        if self.previous_wheel_stamp is not None and not 0 < stamp-self.previous_wheel_stamp <= .25:
            raise ValueError('Wheel feedback gap or non-increasing timestamp')
        self.previous_wheel_stamp = stamp
        self.pending.append((stamp, list(wheels)))
        if len(self.pending) > 32 or stamp-self.pending[0][0] > .25:
            raise ValueError('Angular feedback does not cover wheel timestamps')
        self._drain()

    def _drain(self):
        while self.pending and self.rates and self.pending[0][0] <= self.rates[-1][0]:
            stamp, wheels = self.pending.popleft()
            if stamp < self.rates[0][0]:
                if self.origin_yaw is not None:
                    raise ValueError('Wheel timestamp outside angular history')
                continue  # Startup packet preceding the first angular sample.
            yaw, angular = self.rates[-1][2], self.rates[-1][1]
            for a, b in zip(self.rates, list(self.rates)[1:]):
                if a[0] <= stamp <= b[0]:
                    dt = stamp-a[0]
                    acceleration = (b[1]-a[1])/(b[0]-a[0])
                    angular = a[1]+acceleration*dt
                    yaw = a[2]+a[1]*dt+acceleration*dt*dt/2
                    break
            if self.origin_yaw is None:
                self.origin_yaw = yaw
            self.wheels.update(stamp, wheels, angular, integrated_yaw=yaw-self.origin_yaw)
