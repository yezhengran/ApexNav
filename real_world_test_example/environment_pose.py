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
    if origin.get('source') != 'lidar' or current.get('source') != 'lidar':
        raise ValueError('Environmental pose required; CAN is not a substitute')
    dx, dy = np.asarray(current['xy_m'])-origin['xy_m']
    c, s = math.cos(origin['yaw_rad']), math.sin(origin['yaw_rad'])
    offset = current.get('drive_axle_offset_m', [0., 0.])
    if offset != origin.get('drive_axle_offset_m', [0., 0.]):
        raise ValueError('Axle reference changed during motion')
    a = transform(*origin['xy_m'], origin['yaw_rad'])@np.array([*offset, 1.])
    b = transform(*current['xy_m'], current['yaw_rad'])@np.array([*offset, 1.])
    return dict(source='lidar', forward_m=float(c*dx+s*dy), lateral_m=float(-s*dx+c*dy),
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

    def start(self): pass
    def close(self): pass

    def sample(self, stamp=None):
        data = json.loads(self.path.read_text())
        if data.get('state') != 'tracking' or data.get('source') != 'lidar':
            raise ValueError('Environmental localization is not tracking')
        if self.session is not None and data['session_id'] != self.session:
            raise ValueError('Environmental origin/session changed')
        self.session = data['session_id']
        rows = data['history']
        if not 2 <= len(rows) <= 30:
            raise LookupError('Waiting for environmental pose history')
        latest = rows[-1]
        if (latest['sequence'] < self.last_sequence
                or not 0 <= time.monotonic()-latest['receive_monotonic_s'] <= .20
                or not 0 <= time.time()-latest['receive_wall_s'] <= .25):
            raise ValueError('Environmental pose expired or regressed')
        self.last_sequence = latest['sequence']
        self.status = latest
        requested = latest['receive_wall_s'] if stamp is None else stamp
        for a, b in zip(rows, rows[1:]):
            ta, tb = a['receive_wall_s'], b['receive_wall_s']
            if not 0 < tb-ta <= .25:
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
