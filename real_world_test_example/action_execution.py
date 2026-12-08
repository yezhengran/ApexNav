"""Bounded ObjectNav actions; environmental pose decides progress/completion.

Pure policy/geometry. No ROS, devices, models, implicit free space or CAN pose.
"""
import math
import struct

import numpy as np

from .environment_pose import relative_motion
from .tracer_move_10cm import StopProbe, delta32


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
    if (pose.get('source') != 'lidar' or pose.get('state') != 'tracking'
            or pose.get('coordinate_frame') != 'world' or not pose.get('matched')
            or not all(math.isfinite(v) for v in [*pose['xy_m'], pose['yaw_rad']])
            or not 0 <= now-pose['receive_monotonic_s'] <= .2):
        raise StopProbe('Environmental pose invalid or expired; no CAN fallback')


class ActionGuard:
    def __init__(self, request, pose, wheels, now):
        validate_pose(pose, now)
        self.request, self.origin = request, dict(pose)
        self.started = self.previous_tick = self.last_progress = now
        self.previous_wheels = wheels
        self.wheel_travel = [0., 0.]
        self.integral = [0., 0.]
        self.previous_command = (0, 0)
        self.sequence = pose['sequence']
        self.best = 0.

    def measure(self, pose, now):
        validate_pose(pose, now)
        if pose['sequence'] < self.sequence:
            raise StopProbe('Environmental sequence regressed')
        self.sequence = pose['sequence']
        measured = relative_motion(self.origin, pose)
        if self.request['action'] == 1:
            if (not -.01 <= measured['forward_m'] <= .27 or abs(measured['lateral_m']) > .035
                    or abs(measured['angle_deg']) > 5):
                raise StopProbe('Forward overshoot, lateral or heading deviation')
        else:
            sign = 1 if self.request['action'] == 2 else -1
            if (not -1 <= sign*measured['angle_deg'] <= 20
                    or measured['drive_axle_displacement_m'] > .06 or measured['displacement_m'] > .15):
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
        if now-self.last_progress > 1.5:
            raise StopProbe('No environmental progress; no automatic retry')
        self.previous_command = tuple(int(np.clip(want, old-step, old+step)) for want, old, step in
                                      zip(desired, self.previous_command, (5, 20)))
        return self.previous_command, result

    def final(self, pose, now):
        result = self.measure(pose, now)
        if self.request['action'] == 1:
            valid = .24 <= result['forward_m'] <= .265 and abs(result['angle_deg']) <= 3
        else:
            valid = 17 <= abs(result['angle_deg']) <= 19.5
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

    def __init__(self, *, padding=.10, height=1.1):
        if not .08 <= padding <= .30 or not .25 <= height <= 1.8:
            raise ValueError('Invalid measured footprint envelope')
        self.padding, self.height = padding, height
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
        # Dense samples include both edges; padding includes cell discretization
        # and mounting error, in addition to the actual rectangular body size.
        xx, yy = np.meshgrid(np.linspace(-.21375-self.padding, .21375+self.padding, 29),
                             np.linspace(-.208-self.padding, .208+self.padding, 29))
        c, s = math.cos(yaw), math.sin(yaw)
        return self.cells(np.column_stack((x+c*xx.ravel()-s*yy.ravel(), y+s*xx.ravel()+c*yy.ravel())))

    def check(self, pose, command, now, *, horizon=.6):
        if (self.frame_stamp is None or self.scan_stamp is None
                or not 0 <= now-self.frame_stamp <= .5 or not 0 <= now-self.scan_stamp <= .25):
            raise StopProbe('Collision sensors stale or missing')
        # Never mark a robot's starting footprint as observed free. Body corners
        # and the entire new swept area must be in actual observed floor cells.
        v, w = np.array(command)/1000
        x, y = pose['xy_m']; yaw = pose['yaw_rad']
        offset = pose.get('drive_axle_offset_m', [0., 0.])
        ax, ay = x+math.cos(yaw)*offset[0]-math.sin(yaw)*offset[1], y+math.sin(yaw)*offset[0]+math.cos(yaw)*offset[1]
        swept = set()
        for t in np.linspace(0., horizon, 13):
            theta = yaw+w*t
            if abs(w) > 1e-8:
                px, py = ax+v/w*(math.sin(theta)-math.sin(yaw)), ay-v/w*(math.cos(theta)-math.cos(yaw))
            else:
                px, py = ax+v*t*math.cos(yaw), ay+v*t*math.sin(yaw)
            px -= math.cos(theta)*offset[0]-math.sin(theta)*offset[1]
            py -= math.sin(theta)*offset[0]+math.cos(theta)*offset[1]
            swept.update(self.footprint(px, py, theta))
        if swept & self.obstacles:
            raise StopProbe('Obstacle intersects inflated swept footprint')
        unknown = swept-self.free
        if unknown:
            raise StopProbe(f'Unobserved floor in swept footprint ({len(unknown)} cells)')
        return dict(swept_cells=len(swept), unknown_cells=0, obstacle_cells=0)
