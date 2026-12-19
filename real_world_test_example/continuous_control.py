"""Pure environmental path follower; no ROS, hardware or model dependencies."""
import math
from copy import deepcopy
import threading
import time

from .action_execution import StopProbe, CollisionBlocked, PoseTimingError, validate_pose, validate_grid_time
from .environment_pose import relative_motion


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def lookahead(points, xy, distance=.30, *, extend=False):
    """Project onto the nearest segment, then walk along the polyline."""
    if len(points) < 2:
        raise StopProbe('Path needs at least two points')
    best = None
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length2 = dx*dx+dy*dy
        t = max(0., min(1., ((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/length2)) if length2 else 0.
        q = (a[0]+t*dx, a[1]+t*dy)
        error = math.dist(xy, q)
        if best is None or error < best[0]: best = (error, i, q)
    error, i, q = best
    if error > .25: raise StopProbe('Robot left the planned path corridor')
    def along(length):
        start = q
        vertices = []
        for b in points[i+1:]:
            segment = math.dist(start, b)
            if segment >= length and segment > 0:
                return tuple(start[j]+length/segment*(b[j]-start[j]) for j in range(2)), vertices
            length -= segment
            vertices.append(b)
            start = b
        return points[-1], vertices

    near, _ = along(distance)
    if not extend or error > .05 or math.dist(xy, points[-1]) < .55:
        return near
    far, vertices = along(.50)
    # Only extend on a nearly straight section. Check every intermediate
    # vertex against the chord, including turns hidden between its endpoints.
    dx, dy = far[0]-xy[0], far[1]-xy[1]
    span = math.hypot(dx, dy)
    if span < .40:
        return near
    previous = 0.
    for x, y in vertices:
        progress = ((x-xy[0])*dx+(y-xy[1])*dy)/span
        offset = abs((x-xy[0])*dy-(y-xy[1])*dx)/span
        if progress < previous or progress > span+1e-9 or offset > .025:
            return near
        previous = progress
    return far


class Follower:
    """50 Hz streaming controller, independent of semantic observation cadence."""
    def __init__(self, token, pose, now, *, distance_limit=6., turn_limit=None,
                 alternative_turns=False, smooth_tracking=False, grid_only=False, supervised_retreat=False):
        self.supervised_retreat = supervised_retreat and grid_only and smooth_tracking
        self.grid_only=grid_only
        self.token, self.origin, self.previous_pose = token, deepcopy(pose), deepcopy(pose)
        self.previous_tick = self.progress_time = now
        self.progress_pose = deepcopy(pose)
        self.distance = self.turn = self.command_distance = self.command_turn = 0.
        self.raw_distance = self.raw_turn = 0.
        self.last_command_time = -math.inf
        self.distance_limit, self.turn_limit = distance_limit, turn_limit
        self.previous_command = (0., 0.)
        self.route_id, self.route_signature, self.scan_target = -1, None, None
        self.reached = False
        self.alternative_turns = alternative_turns
        self.smooth_tracking = smooth_tracking
        self.tracking_point = None
        self.turn_goal = self.turn_heading = self.turn_error = None
        self.alternative_target = None
        self.turn_attempted = False
        self.alternative_turn_count = 0
        self.validate(pose, now)

    def reset_turn(self):
        self.turn_goal = self.turn_heading = self.turn_error = None
        self.alternative_target = None
        self.turn_attempted = False

    def heading_error(self, mode, goal, heading, yaw):
        # A planner revision every 0.5 s is not a new destination. Keep the
        # chosen turn direction across small changes, but release it on reroute.
        if (self.turn_goal is None or self.turn_goal[0] != mode
                or math.dist(self.turn_goal[1], goal) > .4
                or abs(wrap(heading-self.turn_heading)) > math.pi/3):
            self.reset_turn()
            self.turn_goal, self.turn_heading = (mode, tuple(goal)), heading
        error = wrap(heading-yaw)
        if self.alternative_target is not None:
            target = self.alternative_target+wrap(heading-self.alternative_target)
            error = target-yaw
            if abs(error) < .04:
                self.alternative_target = None
                error = wrap(heading-yaw)
            else:
                self.alternative_target = target
        self.turn_error = error
        return error

    def try_alternative_turn(self, pose, command, check):
        """After blockage, select one clear opposite arc; caller sends zero now.

        Only PATH/FACE pure turns qualify. Subsequent commands ramp from zero,
        stay under the same travel budget, and still pass the ordinary guard.
        SCAN's one reversal remains owned by the planner.
        """
        if (not self.alternative_turns or self.turn_goal is None or self.turn_attempted
                or command[0] != 0 or command[1] == 0 or self.reached
                or abs(self.turn_error) <= .1 or command[1]*self.turn_error <= 0):
            return False
        self.turn_attempted = True
        opposite = -50 if command[1] > 0 else 50
        try:
            check(pose, (0, opposite))
        except CollisionBlocked:
            return False
        self.alternative_target = (pose['yaw_rad']+self.turn_error
                                   -math.copysign(2*math.pi, self.turn_error))
        self.alternative_turn_count += 1
        return True

    def validate(self, pose, now):
        validate_pose(pose, now)
        if ((self.grid_only and pose['source']!='rgbd') or pose['source'] != self.origin['source']
                or pose.get('session_id') != self.origin.get('session_id')
                or (pose['source'] == 'rgbd' and (pose.get('localization_mode') != 'rgbd_direct'
                    or not pose.get('session_id') or pose.get('scan_profile') != ('rgbd_grid' if self.grid_only else 'front150')))
                or pose['sequence'] < self.previous_pose['sequence']):
            raise StopProbe('Continuous navigation requires the same live localization session')

    def account_tick(self, now, *, braked=False):
        """Charge the last command even when a new pose could not be read."""
        self.tracking_point = None
        dt = now-self.previous_tick
        if not 0 <= dt <= (.2 if braked else .1):
            raise StopProbe('Continuous control loop delayed')
        self.previous_tick = now
        # Count the last sent command even when this tick detects stale pose
        # and the executor switches to zero instead of accepting a new pose.
        self.command_distance += abs(self.previous_command[0])*dt
        self.command_turn += abs(self.previous_command[1])*dt
        return dt

    def command(self, route, pose, now, wall_ns, heartbeat_ns, *, braked=False):
        dt=self.account_tick(now,braked=braked)
        self.validate(pose, now)
        if pose['source'] == 'rgbd':
            # Leave a control tick before the independent hard 250 ms scan
            # expiry. A fresh camera frame must never mask a late laser pair.
            stamp = pose.get('collision_stamp_s')
            if stamp is None:
                raise StopProbe('Direct RGB-D requires a paired collision map or scan')
            if self.grid_only:
                validate_grid_time(pose,stamp,wall_ns*1e-9)
            elif not 0 <= wall_ns*1e-9-stamp <= .23:
                raise PoseTimingError(pose,wall_ns*1e-9-stamp,.23)
        if pose['sequence'] != self.previous_pose['sequence']:
            delta = relative_motion(self.previous_pose, pose)
            if delta['drive_axle_displacement_m'] > .12 or abs(delta['yaw_rad']) > math.radians(10):
                raise StopProbe('Environmental pose jumped')
            self.raw_distance += delta['drive_axle_displacement_m']
            self.raw_turn += abs(delta['yaw_rad'])
            if now-self.last_command_time <= .5:
                self.distance += delta['drive_axle_displacement_m']
                self.turn += abs(delta['yaw_rad'])
            self.previous_pose = deepcopy(pose)
        if self.distance_limit is not None and max(self.distance, self.command_distance) > self.distance_limit:
            raise StopProbe('Continuous task travel budget exceeded (distance)')
        # Accumulate both measures even for time-bounded sessions.
        if self.turn_limit is not None and max(self.turn, self.command_turn) > self.turn_limit:
            raise StopProbe('Continuous task travel budget exceeded (turn)')
        if route is None:
            self.reset_turn()
            self.previous_command = (0., 0.)
            return (0, 0)
        if (route['token'] != self.token or route['frame'] != 'world'
                or not 0 <= wall_ns-route['stamp_ns'] <= 750_000_000
                or route['id'] < self.route_id or (route['mode'] not in (0, 1, 2, 3) and
                    not (self.supervised_retreat and route['mode']==4))):
            raise StopProbe('Stale, regressed or wrong-task route')
        terminal = route.get('reason') == 'measured_approach'
        signature = (route['mode'], tuple(map(tuple, route['points'])), route['heading'], route['rotation'], terminal)
        if not all(math.isfinite(x) for x in [route['heading'], route['rotation'], *[v for p in route['points'] for v in p]]):
            raise StopProbe('Nonfinite route')
        if route['id'] == self.route_id and signature != self.route_signature:
            raise StopProbe('Route changed without revision')
        if route['id'] != self.route_id:
            self.route_id, self.route_signature = route['id'], signature
            if route['mode'] == 2:
                if not 0 < abs(route['rotation']) <= 2*math.pi: raise StopProbe('Invalid scan angle')
                self.scan_target = pose['yaw_rad']+route['rotation']
            self.reached = False
        mode = route['mode']
        if mode == 0:
            self.reset_turn()
            self.previous_command = (0., 0.)
            self.progress_pose, self.progress_time = deepcopy(pose), now
            return (0, 0)
        if not 0 <= wall_ns-heartbeat_ns <= 750_000_000:
            raise StopProbe('Semantic transport heartbeat expired')
        if mode == 4:
            # The independent, single-use retreat gate owns this mode.
            self.reset_turn()
            return (0,0)
        v = 0.
        if mode == 1:
            target = lookahead(route['points'], pose['xy_m'], distance=.40 if terminal else .30,
                               extend=self.smooth_tracking and not terminal)
            self.tracking_point = target
            remaining = math.dist(pose['xy_m'], route['points'][-1])
            heading = math.atan2(target[1]-pose['xy_m'][1], target[0]-pose['xy_m'][0])
            error = self.heading_error(mode, route['points'][-1], heading, pose['yaw_rad'])
            self.reached = remaining < (.03 if terminal else .08)
            if abs(error) < (.30 if terminal else .5) and not self.reached:
                v = min(.03, max(.008, remaining*.2))*max(0., math.cos(error))
                if terminal:
                    # Reduce forward travel while the offset axle swings the
                    # rear of the platform outwards during a turn.
                    v *= min(1., (.30-abs(error))/.18)
        elif mode == 2:
            self.reset_turn()
            error = self.scan_target-pose['yaw_rad']
            signed_error = error*(1 if route['rotation'] > 0 else -1)
            if signed_error < -.08: raise StopProbe('Scan overshoot')
            self.reached = signed_error <= .015
        else:
            error = self.heading_error(mode, (0., 0.), route['heading'], pose['yaw_rad'])
            self.reached = abs(error) <= .04
        # Keep deliberate SCAN/FACE and pivot turns unchanged. A small
        # deadband suppresses steering noise when following a path.
        if self.smooth_tracking and v:
            steering = math.copysign(max(0., abs(error)-math.radians(1.5)), error)
            w = max(-.06, min(.06, .35*steering))
        else:
            w = max(-(.06 if v else .1), min(.06 if v else .1, .8*error))
        if self.reached:
            v = w = 0.
        else:
            # Acceleration limiting survives replans: a new route is not a stop.
            pv, pw = self.previous_command
            v = max(pv-.04*dt, min(pv+.04*dt, v))
            w = max(pw-.20*dt, min(pw+.20*dt, w))
            if v > 0: w = max(-.06, min(.06, w))
        d = relative_motion(self.progress_pose, pose)
        if (not (v or w) or d['drive_axle_displacement_m'] > .001 or abs(d['yaw_rad']) > .002):
            self.progress_pose, self.progress_time = deepcopy(pose), now
        elif now-self.progress_time > 3.:
            raise StopProbe('No environmental motion progress')
        command = (round(v*1000), round(w*1000))
        return command

    def accept_command(self, command, now):
        self.previous_command = tuple(value/1000 for value in command)
        if command != (0, 0): self.last_command_time = now
        else: self.progress_pose, self.progress_time = deepcopy(self.previous_pose), now


class InferenceSlot:
    """Exactly one immutable exposure in flight. No queue of stale images."""
    def __init__(self):
        self.thread = None
        self.result = self.error = None
        self.started = None

    def start(self, operation):
        if self.thread is not None: raise RuntimeError('Inference already in flight')
        self.result = self.error = None
        self.started = time.monotonic()
        def work():
            try: self.result = operation()
            except BaseException as exc: self.error = exc
        self.thread = threading.Thread(target=work, daemon=True)
        self.thread.start()

    def ready(self):
        return self.thread is not None and not self.thread.is_alive()

    def take(self):
        if not self.ready(): raise RuntimeError('Inference not ready')
        self.thread = None
        if self.error is not None: raise self.error
        return self.result
