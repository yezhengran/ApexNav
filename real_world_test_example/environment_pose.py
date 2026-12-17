"""One environmental pose contract for control, metrics and ROS publication.

No CAN input or fallback. URG timestamps are receipt-based, with an explicit
100 ms scan-time uncertainty; they are not hardware synchronized to RGB-D.
"""
import json
import math
from pathlib import Path
import time

import numpy as np

from .laser_registration import transform


ADAPTIVE_VISUAL_AGE_MS = 400


def odometry_age_ms(source, adaptive):
    """ROS and direct RGB-D age limit. Laser motor and scan gates are independent."""
    return ADAPTIVE_VISUAL_AGE_MS if source == 'rgbd' and adaptive else 250


class BasePose:
    def __init__(self, mount):
        values = [*mount['translation_m'], mount['yaw_rad']]
        if len(values) != 4 or not all(math.isfinite(v) for v in values):
            raise ValueError('Invalid laser mount')
        if math.hypot(*values[:2]) > .30 or abs(values[3]) > math.pi:
            raise ValueError('Laser mount outside robot envelope')
        self.mount = dict(mount)
        self.axle = mount.get('drive_axle_offset_m', [0., 0.])
        if len(self.axle) != 2 or not all(math.isfinite(v) for v in self.axle) or math.hypot(*self.axle) > .2:
            raise ValueError('Invalid axle offset')
        self.extrinsic = transform(values[0], values[1], values[3])

    def convert(self, laser):
        if laser.get('coordinate_frame') != 'laser_unaligned':
            raise ValueError('Expected raw laser pose')
        # B0<-B(t) = (B<-L) (L0<-L(t)) (L<-B). Translation
        # caused solely by the offset sensor tracing an arc is removed here.
        result = self.extrinsic @ transform(*laser['xy_m'], laser['yaw_rad']) @ np.linalg.inv(self.extrinsic)
        return dict(laser, xy_m=result[:2, 2].tolist(), coordinate_frame='world',
            child_frame='base_link', source='lidar', state='tracking',
            stamp_ns=int(laser['receive_wall_s']*1e9),
            time_uncertainty_s=.10, mount_estimated=True, navigation_ready=False,
            diagnostic_only=False, drive_axle_offset_m=self.axle,
            drive_axle_world_xy_m=(result[:2, :2]@self.axle+result[:2, 2]).tolist())


def relative_motion(origin, current):
    """Signed forward/lateral displacement in the starting body frame."""
    source = origin.get('source')
    if source not in ('lidar', 'rgbd') or current.get('source') != source:
        raise ValueError('Environmental pose required; CAN is not a substitute')
    if source == 'rgbd' and origin.get('session_id') != current.get('session_id'):
        raise ValueError('RGB-D localization session changed')
    dx, dy = np.asarray(current['xy_m'])-origin['xy_m']
    c, s = math.cos(origin['yaw_rad']), math.sin(origin['yaw_rad'])
    offset = current.get('drive_axle_offset_m', [0., 0.])
    if offset != origin.get('drive_axle_offset_m', [0., 0.]):
        raise ValueError('Axle reference changed during motion')
    a = transform(*origin['xy_m'], origin['yaw_rad'])@np.array([*offset, 1.])
    b = transform(*current['xy_m'], current['yaw_rad'])@np.array([*offset, 1.])
    return dict(source=source, forward_m=float(c*dx+s*dy), lateral_m=float(-s*dx+c*dy),
        displacement_m=float(math.hypot(dx, dy)),
        drive_axle_displacement_m=float(np.linalg.norm(b[:2]-a[:2])),
        yaw_rad=current['yaw_rad']-origin['yaw_rad'],
        angle_deg=math.degrees(current['yaw_rad']-origin['yaw_rad']))


class EnvironmentReceiver:
    """Read the same atomic pose history that the motor guard consumes.

    Interpolate only between real samples; no extrapolation or CAN fallback.
    Runs in a separate ROS process, so a hung publisher cannot block stopping.
    """
    def __init__(self, path):
        self.path = Path(path)
        self.session = None
        self.last_sequence = -1
        self.status = None
        self.source = None
        self.history = []
        self.snapshot = None

    def start(self): pass
    def close(self): pass

    def sample(self, stamp=None):
        data = json.loads(self.path.read_text())
        source = data.get('source')
        if data.get('state') != 'tracking' or source not in ('lidar', 'rgbd'):
            raise ValueError('Environmental localization is not tracking: '+str(data.get('error') or data.get('state')))
        if self.source is not None and source != self.source:
            raise ValueError('Environmental localization source changed')
        self.source = source
        if self.session is not None and data['session_id'] != self.session:
            raise ValueError('Environmental origin/session changed')
        self.session = data['session_id']
        rows = data['history']
        if not 2 <= len(rows) <= 30:
            raise LookupError('Waiting for environmental pose history')
        latest = rows[-1]
        mono_key = 'exposure_monotonic_s' if source == 'rgbd' else 'receive_monotonic_s'
        wall_key = 'exposure_wall_s' if source == 'rgbd' else 'receive_wall_s'
        max_age = .5 if source == 'rgbd' else .20
        if (latest['sequence'] < self.last_sequence or any(row.get('source') != source for row in rows)):
            raise ValueError('Environmental pose expired or regressed')
        from .action_execution import PoseTimingError
        ages = ((time.monotonic()-latest[mono_key], max_age),
                (time.time()-latest[wall_key], .5 if source == 'rgbd' else .25))
        # A late monotonic stamp must not hide a future/invalid wall stamp.
        for age, limit in ages:
            if not math.isfinite(age) or age < 0:
                raise PoseTimingError(latest, age, limit)
        for age, limit in ages:
            if age > limit:
                raise PoseTimingError(latest, age, limit)
        self.last_sequence = latest['sequence']
        self.status = latest
        self.history = rows
        self.snapshot = data
        requested = latest[wall_key] if stamp is None else stamp
        for a, b in zip(rows, rows[1:]):
            ta, tb = a[wall_key], b[wall_key]
            if not 0 < tb-ta <= (.5 if source == 'rgbd' else .25):
                raise ValueError('Environmental timestamp gap')
            if ta <= requested <= tb:
                fraction = (requested-ta)/(tb-ta)
                aa, bb = np.array([*a['xy_m'], a['yaw_rad']]), np.array([*b['xy_m'], b['yaw_rad']])
                if not np.isfinite([*aa, *bb, fraction]).all():
                    raise ValueError('Invalid environmental coordinates')
                x, y, yaw = aa+(bb-aa)*fraction
                d = relative_motion(a, b)
                return requested, x, y, yaw, d['forward_m']/(tb-ta), d['yaw_rad']/(tb-ta)
        raise LookupError('RGB-D stamp not bracketed by environmental samples')

    def camera_at(self, stamp):
        """RGB-D mapping retains observed camera roll/pitch, not just base yaw."""
        self.sample(stamp)
        if self.source != 'rgbd':
            raise ValueError('Full camera pose is available only from RGB-D odometry')
        import cv2
        for a, b in zip(self.history, self.history[1:]):
            ta, tb = a['exposure_wall_s'], b['exposure_wall_s']
            if ta <= stamp <= tb:
                f = (stamp-ta)/(tb-ta)
                aa, bb = np.asarray(a['camera_world']), np.asarray(b['camera_world'])
                delta = cv2.Rodrigues(aa[:3, :3].T@bb[:3, :3])[0]
                rotation = aa[:3, :3]@cv2.Rodrigues(delta*f)[0]
                vector = cv2.Rodrigues(rotation)[0].ravel()
                theta = np.linalg.norm(vector)
                quaternion = np.r_[vector*(math.sin(theta/2)/theta if theta > 1e-12 else .5), math.cos(theta/2)]
                return aa[:3, 3]*(1-f)+bb[:3, 3]*f, quaternion
        raise LookupError('RGB-D camera pose not bracketed')
