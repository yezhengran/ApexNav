"""Bounded ObjectNav actions; environmental pose decides progress/completion.

Pure policy/geometry. No ROS, devices, models, implicit free space or CAN pose.
"""
from dataclasses import dataclass
import math
import struct

import numpy as np

from .environment_pose import relative_motion, odometry_age_ms
from .tracer_move_10cm import StopProbe, delta32


@dataclass(frozen=True)
class MotionTolerance:
    forward_reverse_m: float = .01
    forward_max_m: float = .27
    lateral_m: float = .035
    heading_deg: float = 5.
    turn_reverse_deg: float = 1.
    turn_max_deg: float = 20.
    axle_drift_m: float = .06
    body_drift_m: float = .15
    forward_final_min_m: float = .24
    forward_final_max_m: float = .265
    final_heading_deg: float = 3.
    turn_final_min_deg: float = 17.
    turn_final_max_deg: float = 19.5
    progress_timeout_s: float = 1.5
    stop_translation_m: float = .01
    stop_angle_deg: float = .5
    can_reverse_mm_s: int = 5
    can_forward_mm_s: int = 50
    can_turn_linear_mm_s: int = 10
    can_angular_mrad_s: int = 180


MOTION_TOLERANCES = {
    'strict': MotionTolerance(),
    # Lower precision for supervised navigation; these are acceptance/fault
    # bounds, not new command speeds or claims of localization accuracy.
    'navigation': MotionTolerance(forward_reverse_m=.02, forward_max_m=.32,
        lateral_m=.08, heading_deg=10., turn_reverse_deg=3., turn_max_deg=24.,
        axle_drift_m=.12, body_drift_m=.25, forward_final_min_m=.20,
        forward_final_max_m=.30, final_heading_deg=8., turn_final_min_deg=14.,
        turn_final_max_deg=22., progress_timeout_s=3., stop_translation_m=.02,
        stop_angle_deg=1., can_reverse_mm_s=10, can_forward_mm_s=60,
        can_turn_linear_mm_s=20, can_angular_mrad_s=220),
}


class CollisionBlocked(StopProbe):
    """Recoverable geometric refusal; stale sensors and protocol faults are not."""


class MeasuredBlock(CollisionBlocked):
    """Live occupancy or a measured low surface/drop, never a missing observation."""


class PoseTimingError(StopProbe):
    def __init__(self, pose, age_s, limit_s):
        self.age_s, self.limit_s = age_s, limit_s
        self.diagnostics = dict(source=pose.get('source'), sequence=pose.get('sequence'),
                                age_s=age_s, limit_s=limit_s,
                                registration_profile=pose.get('registration_profile'))
        recover = (pose.get('source') == 'rgbd' and pose.get('localization_mode') == 'rgbd_direct'
                   and pose.get('adaptive_visual') is True and pose.get('visual_recovery') is True
                   and limit_s in (.23, .4, .5))
        self.wait_limit_s = 2. if recover else 1.
        self.transient = (pose.get('scan_profile') in ('front150','rgbd_grid')
            and ((pose.get('source') == 'lidar' and pose.get('registration_profile') == 'front150_navigation')
                 or (pose.get('source') == 'rgbd' and pose.get('localization_mode') == 'rgbd_direct'))
            and math.isfinite(age_s) and limit_s < age_s <= (2. if recover else .75))
        super().__init__('Environmental pose invalid or expired; no CAN fallback: '
                         f'{self.diagnostics}')


class GridTimingError(PoseTimingError):
    """Only an expired, previously validated occupancy snapshot is recoverable."""
    def __init__(self, pose, stamp, now):
        super().__init__(pose, now-stamp, .4)
        self.stamp = stamp
        self.transient = (self.age_s > .4 and math.isfinite(self.age_s) and stamp > 0 and
                          pose.get('scan_profile') == 'rgbd_grid' and pose.get('source') == 'rgbd' and
                          pose.get('localization_mode') == 'rgbd_direct' and
                          pose.get('adaptive_visual') is True and pose.get('visual_recovery') is True)
        self.args = (f'RGB-D collision grid expired (age={self.age_s:.4f}s)',)


def validate_grid_time(pose, stamp, now):
    if not math.isfinite(stamp) or not math.isfinite(now) or stamp<=0 or stamp>now:
        raise StopProbe('Invalid RGB-D grid timestamp')
    if now-stamp>.4:
        raise GridTimingError(pose,stamp,now)


class PoseBacklogWait:
    """A bounded zero-motion wait, only for navigation-profile scheduling age."""
    def __init__(self): self.since = None

    def clear(self): self.since = None

    def hold(self, error, now):
        if not error.transient: raise error
        if self.since is None: self.since = now
        if not math.isfinite(now) or not 0 <= now-self.since <= error.wait_limit_s:
            raise StopProbe('Fresh environmental pose unavailable for one second' if error.wait_limit_s == 1.
                            else 'Fresh visual pose unavailable for two seconds')


def validate_request(request, token, previous_id, now_ns):
    if (not isinstance(request, dict)
            or any(type(request.get(k)) is not int for k in ('task_token', 'request_id', 'action', 'issued_ns'))
            or request['task_token'] != token or request['request_id'] <= previous_id
            or not 0 <= now_ns-request['issued_ns'] <= 1_000_000_000):
        raise StopProbe('Stale, replayed or wrong-task motion request')
    action = request['action']
    if action not in (1, 2, 3):
        raise StopProbe('Unsupported physical action')
    expected = (.25, 0.) if action == 1 else (0., math.pi/10*(1 if action == 2 else -1))
    for key, value in zip(('forward_m', 'yaw_rad'), expected):
        if type(request.get(key)) not in (int, float) or not math.isclose(request[key], value, abs_tol=1e-9):
            raise StopProbe('Action geometry differs from shared planner contract')
    for key, low, high in [('max_linear_m_s', .01, .03), ('max_angular_rad_s', .05, .1),
                           ('max_duration_s', 1., 15.)]:
        value = request.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise StopProbe('Invalid motion limit: '+key)
    return dict(request)


def motion_payload(linear_mm_s, angular_mrad_s):
    if (type(linear_mm_s) is not int or type(angular_mrad_s) is not int
            or not 0 <= linear_mm_s <= 30 or abs(angular_mrad_s) > 100
            or (linear_mm_s and abs(angular_mrad_s) > 60)):
        raise StopProbe('Motion exceeds reviewed wire limits')
    return struct.pack('>hhhh', linear_mm_s, angular_mrad_s, 0, 0)


def validate_pose(pose, now):
    source = pose.get('source')
    stamp = pose.get('exposure_monotonic_s') if source == 'rgbd' else pose.get('receive_monotonic_s')
    if (source not in ('lidar', 'rgbd') or pose.get('state') != 'tracking'
            or pose.get('coordinate_frame') != 'world' or not pose.get('matched')
            or not all(math.isfinite(v) for v in [*pose['xy_m'], pose['yaw_rad']])
            or stamp is None):
        raise StopProbe('Environmental pose invalid or expired; no CAN fallback')
    age, limit = now-stamp, .5 if source == 'rgbd' else .2
    if source == 'rgbd' and pose.get('localization_mode') == 'rgbd_direct':
        limit = odometry_age_ms(source, pose.get('adaptive_visual') is True)/1000
    if not 0 <= age <= limit:
        raise PoseTimingError(pose, age, limit)


class ActionGuard:
    def __init__(self, request, pose, wheels, now, *, motion_profile='strict'):
        self.tolerance = MOTION_TOLERANCES[motion_profile]
        validate_pose(pose, now)
        if motion_profile == 'navigation' and pose.get('source') != 'lidar':
            raise StopProbe('Navigation tolerance requires laser localization')
        self.request, self.origin = request, dict(pose)
        self.started = self.previous_tick = self.last_progress = now
        self.previous_wheels = wheels
        self.wheel_travel = [0., 0.]
        self.integral = [0., 0.]
        self.previous_command = (0, 0)
        self.sequence = pose['sequence']
        self.source = pose['source']
        self.best = 0.

    def measure(self, pose, now):
        validate_pose(pose, now)
        if pose['source'] != self.source:
            raise StopProbe('Environmental pose source changed during action')
        if pose['sequence'] < self.sequence:
            raise StopProbe('Environmental sequence regressed')
        self.sequence = pose['sequence']
        measured = relative_motion(self.origin, pose)
        tol = self.tolerance
        if self.request['action'] == 1:
            if (not -tol.forward_reverse_m <= measured['forward_m'] <= tol.forward_max_m
                    or abs(measured['lateral_m']) > tol.lateral_m
                    or abs(measured['angle_deg']) > tol.heading_deg):
                raise StopProbe('Forward overshoot, lateral or heading deviation')
        else:
            sign = 1 if self.request['action'] == 2 else -1
            if (not -tol.turn_reverse_deg <= sign*measured['angle_deg'] <= tol.turn_max_deg
                    or measured['drive_axle_displacement_m'] > tol.axle_drift_m
                    or measured['displacement_m'] > tol.body_drift_m):
                raise StopProbe('Turn overshoot, reverse direction or axle drift')
        return measured

    def command(self, pose, wheels, now):
        dt = now-self.previous_tick
        if not 0 <= dt <= .10 or now-self.started >= self.request['max_duration_s']:
            raise StopProbe('Control loop delayed or action deadline exceeded')
        self.previous_tick = now
        self.integral = [v+abs(c)/1000*dt for v, c in zip(self.integral, self.previous_command)]
        if self.integral[0] > .35 or self.integral[1] > math.radians(30):
            raise StopProbe('Independent command integral exceeded')
        self.wheel_travel = [d+abs(delta32(v, old)) for d, v, old in
                             zip(self.wheel_travel, wheels, self.previous_wheels)]
        self.previous_wheels = wheels
        if max(self.wheel_travel) > (400 if self.request['action'] == 1 else 100):
            raise StopProbe('Independent wheel fault budget exceeded')
        result = self.measure(pose, now)
        if self.request['action'] == 1:
            progress, target, increment = result['forward_m'], .248, .001
            remaining = .25-progress
            speed = min(self.request['max_linear_m_s'], .01 if remaining < .025 else .03)
            # Small path/heading correction is based only on environmental pose.
            correction = np.clip(-.8*result['yaw_rad']-1.5*result['lateral_m'], -.06, .06)
            desired = (round(1000*speed), round(1000*correction))
        else:
            sign = 1 if self.request['action'] == 2 else -1
            progress, target, increment = sign*result['angle_deg'], 17.7, .1
            speed = min(self.request['max_angular_rad_s'], .05 if progress > 15 else .1)
            desired = (0, sign*round(1000*speed))
        if progress >= target:
            self.previous_command = (0, 0)
            return (0, 0), result
        if progress >= self.best+increment:
            self.best, self.last_progress = progress, now
        if now-self.last_progress > self.tolerance.progress_timeout_s:
            raise StopProbe('No environmental progress; no automatic retry')
        self.previous_command = tuple(int(np.clip(want, old-step, old+step)) for want, old, step in
                                      zip(desired, self.previous_command, (5, 20)))
        return self.previous_command, result

    def final(self, pose, now):
        result = self.measure(pose, now)
        tol = self.tolerance
        if self.request['action'] == 1:
            valid = (tol.forward_final_min_m <= result['forward_m'] <= tol.forward_final_max_m
                     and abs(result['angle_deg']) <= tol.final_heading_deg)
        else:
            valid = tol.turn_final_min_deg <= abs(result['angle_deg']) <= tol.turn_final_max_deg
        if not valid:
            raise StopProbe('Final environmental displacement outside tolerance')
        return result


class ObservedFloor:
    """Floor coverage and obstacles in world coordinates; unknown stays blocked.

    RGB-D floor returns alone add coverage. Laser free rays do not prove the
    absence of objects below its 25 cm scan plane. Obstacles are retained for
    the session; this conservative first executor does not clear occlusions.
    """
    resolution = .05

    def __init__(self, *, padding=.10, height=1.1, left_extent=.208, right_extent=.208):
        if (not .08 <= padding <= .30 or not .25 <= height <= 1.8
                or not .208 <= left_extent <= .50 or not .208 <= right_extent <= .50):
            raise ValueError('Invalid measured footprint envelope')
        self.padding, self.height = padding, height
        self.left_extent, self.right_extent = left_extent, right_extent
        self.free, self.obstacles = set(), set()
        self.frame_stamp = self.scan_stamp = None

    def cells(self, points):
        cells = np.floor(np.asarray(points).reshape(-1, 2)/self.resolution).astype(int)
        return {tuple(p) for p in np.unique(cells, axis=0)}

    def update_depth(self, points_world, stamp):
        points = np.asarray(points_world, float)
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all() or not math.isfinite(stamp):
            raise ValueError('Invalid depth point cloud')
        if self.frame_stamp is not None and stamp <= self.frame_stamp:
            raise ValueError('Depth stamp repeated or regressed')
        ground = np.abs(points[:, 2]) <= .025
        self.free = self.free | self.cells(points[ground, :2])
        obstacles = (points[:, 2] > .03) & (points[:, 2] < self.height)
        self.obstacles = self.obstacles | self.cells(points[obstacles, :2])
        self.frame_stamp = stamp

    def update_laser(self, points_world, stamp):
        points = np.asarray(points_world, float)
        if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all() or not math.isfinite(stamp):
            raise ValueError('Invalid laser cloud')
        if self.scan_stamp is not None and stamp <= self.scan_stamp:
            raise ValueError('Laser stamp repeated or regressed')
        self.obstacles = self.obstacles | self.cells(points)
        self.scan_stamp = stamp

    def footprint(self, x, y, yaw):
        return self._footprints([(x, y, yaw)])

    def _lateral_extents(self, body_only):
        pad=0. if body_only else self.padding
        return self.left_extent+pad, self.right_extent+pad

    def _footprints(self, poses, *, body_only=False):
        # Dense samples include both edges; padding includes cell discretization
        # and mounting error, in addition to the actual rectangular body size.
        pad=0. if body_only else self.padding
        left,right=self._lateral_extents(body_only)
        xx, yy = np.meshgrid(np.linspace(-.21375-pad, .21375+pad, 29),
                             np.linspace(-right, left, 29))
        x, y, c, s = np.asarray([(x, y, math.cos(yaw), math.sin(yaw))
                                 for x, y, yaw in poses]).T[:, :, None]
        # One rasterization for the union, with the same arithmetic order at
        # cell boundaries and no interpolation or reduction in samples.
        return self.cells(np.stack((x+c*xx.ravel()-s*yy.ravel(),
                                    y+s*xx.ravel()+c*yy.ravel()), axis=-1))

    def check(self, pose, command, now, *, horizon=.6):
        self.check_fresh(now)
        return self.check_geometry(pose, command, horizon=horizon)

    def check_fresh(self, now):
        if (self.frame_stamp is None or self.scan_stamp is None
                or not 0 <= now-self.frame_stamp <= .5 or not 0 <= now-self.scan_stamp <= .25):
            raise StopProbe('Collision sensors stale or missing')

    def swept_cells(self, pose, command, horizon, *, body_only=False):
        # Both profiles check all body corners and the new swept area. Coverage
        # comes only from that profile's measured inputs and explicit start seed.
        v, w = np.array(command)/1000
        x, y = pose['xy_m']; yaw = pose['yaw_rad']
        offset = pose.get('drive_axle_offset_m', [0., 0.])
        ax, ay = x+math.cos(yaw)*offset[0]-math.sin(yaw)*offset[1], y+math.sin(yaw)*offset[0]+math.cos(yaw)*offset[1]
        poses = []
        for t in np.linspace(0., horizon, 13):
            theta = yaw+w*t
            if abs(w) > 1e-8:
                px, py = ax+v/w*(math.sin(theta)-math.sin(yaw)), ay-v/w*(math.cos(theta)-math.cos(yaw))
            else:
                px, py = ax+v*t*math.cos(yaw), ay+v*t*math.sin(yaw)
            px -= math.cos(theta)*offset[0]-math.sin(theta)*offset[1]
            py -= math.sin(theta)*offset[0]+math.cos(theta)*offset[1]
            poses.append((px, py, theta))
        if body_only:
            return self._footprints(poses,body_only=True)
        return self._footprints(poses)

    def check_geometry(self, pose, command, *, horizon=.6):
        swept = self.swept_cells(pose, command, horizon)
        if swept & self.obstacles:
            raise CollisionBlocked('Obstacle intersects inflated swept footprint')
        unknown = swept-self.free
        if unknown:
            raise CollisionBlocked(f'Unobserved area in swept footprint ({len(unknown)} cells)')
        return dict(swept_cells=len(swept), unknown_cells=0, obstacle_cells=0)


class LaserPlane(ObservedFloor):
    """Explicit flat-floor 2-D mode, independent of RGB-D floor coverage.

    Free rays describe the scan plane only. The operator-checked starting
    clearance is recorded separately; invalid or self-occluded rays add no free
    cells. Real returns always override both sources of initial clearance.
    """
    def __init__(self, *, padding=.08, initial_clearance=0., left_extent=.208, right_extent=.208,
                 dynamic_obstacles=False):
        super().__init__(padding=padding, left_extent=left_extent, right_extent=right_extent)
        if not math.isfinite(initial_clearance) or not 0 <= initial_clearance <= .4:
            raise ValueError('Starting clearance must be explicitly bounded to 0..40 cm')
        self.initial_clearance = initial_clearance
        self.seeded = False
        self.dynamic_obstacles = dynamic_obstacles
        self.clear_evidence = {}

    def cells(self, points):
        if not self.dynamic_obstacles:
            return super().cells(points)
        values = np.floor(np.asarray(points).reshape(-1, 2)/self.resolution)
        if not np.isfinite(values).all():
            raise StopProbe('Invalid laser map coordinates')
        if np.any(np.abs(values) > 2**31-1):
            return super().cells(points)
        # Sort one integer per cell. Both signed components fit exactly.
        pairs = np.ascontiguousarray(values, dtype=np.int32)
        return set(map(tuple, np.unique(pairs.view(np.int64)).view(np.int32).reshape(-1, 2).tolist()))

    def update_scan(self, ranges, angles, valid, mount, pose, stamp):
        ranges, angles, valid = np.asarray(ranges), np.asarray(angles), np.asarray(valid)
        if (ranges.shape != (682,) or angles.shape != ranges.shape or valid.shape != ranges.shape
                or valid.dtype.kind != 'b' or not np.isfinite(ranges).all() or not np.isfinite(angles).all()):
            raise ValueError('Invalid collision scan')
        valid = valid & (ranges >= .02) & (ranges <= 5.6)
        if np.count_nonzero(valid) < 40:
            raise StopProbe('Insufficient valid collision beams')
        yaw = pose['yaw_rad']; c, s = math.cos(yaw), math.sin(yaw)
        origin = np.asarray(pose['xy_m']) + np.array([[c,-s],[s,c]])@mount['translation_m'][:2]
        bearing = angles[valid]+mount['yaw_rad']+yaw
        rays = np.column_stack((np.cos(bearing),np.sin(bearing)))
        endpoints = origin+rays*ranges[valid,None]
        self.update_laser(endpoints,stamp)
        if not self.seeded:
            # This seed is an operator assertion, not invented sensor evidence.
            margin = self.initial_clearance
            xx, yy = np.meshgrid(np.arange(-.21375-margin,.21375+margin+.0125,.025),
                                  np.arange(-self.right_extent-margin,self.left_extent+margin+.0125,.025))
            points = np.column_stack((c*xx.ravel()-s*yy.ravel(),s*xx.ravel()+c*yy.ravel()))+pose['xy_m']
            self.free = self.free | self.cells(points)
            self.seeded = True
        # Local free-space integration is bounded to 2.5 m; all obstacle returns
        # out to the sensor maximum are retained. No clearing through endpoints.
        steps = np.arange(.025,2.5,.025)
        samples = origin+rays[:,None,:]*steps[None,:,None]
        observed = steps[None,:] < ranges[valid,None]-.05
        visible = self.cells(samples[observed])
        self.free = self.free | visible
        if self.dynamic_obstacles:
            self._check_departures(visible, endpoints, stamp)

    def _check_departures(self, visible, endpoints, stamp):
        # Only a fresh, unobstructed measured ray can subtract old evidence.
        # Protect neighboring cells against small registration shifts. The
        # scene is shallow-copied across threads, so replace sets and counters.
        candidates = self.obstacles & visible
        next_counts = {}
        cleared = set()
        if candidates:
            hits = self.cells(endpoints)
            for x, y in candidates:
                if any((x+i,y+j) in hits for i in (-1,0,1) for j in (-1,0,1)):
                    continue
                cell = (x,y)
                count, start, last = self.clear_evidence.get(cell,(0,stamp,stamp))
                if stamp-last > .25:
                    count, start = 0, stamp
                if count+1 >= 5 and stamp-start >= .4:
                    cleared.add(cell)
                else:
                    next_counts[cell] = (count+1,start,stamp)
        self.obstacles = self.obstacles - cleared
        self.clear_evidence = next_counts

    def check_fresh(self, now):
        if self.scan_stamp is None or not 0 <= now-self.scan_stamp <= .25:
            raise StopProbe('Laser collision scan stale or missing')
