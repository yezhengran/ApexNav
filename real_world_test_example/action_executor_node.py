"""Opt-in finite ROS action executor; default preview never opens CAN.

Requires an already-running finite environmental sensor session, a fixed task
token, observed floor coverage and explicit per-run action/distance budgets.
"""
import argparse
from dataclasses import asdict
import fcntl
import hashlib
import json
import math
from pathlib import Path
import signal
import struct
import tempfile
import threading
import time

from . import tracer_move_10cm as can
from .action_execution import (ActionGuard, StopProbe, GridTimingError, PoseTimingError, PoseBacklogWait, MOTION_TOLERANCES,
    motion_payload, validate_pose, validate_request)
from .environment_pose import relative_motion


class Feedback(can.Feedback):
    def __init__(self):
        super().__init__()
        self.turning = self.reversing = False
        self.motion_profile = 'strict'

    def validate_value(self, can_id, value):
        if can_id == 0x221:
            v, w, lateral, steering = value
            # Turn recordings contain isolated +/-8 mm/s linear feedback.
            # Keep the forward-only reverse limit outside a turn. Progress,
            # axle drift and completion still come from environmental pose;
            # stationary=True retains the parent's stricter +/-5 mm/s check.
            tol = MOTION_TOLERANCES[self.motion_profile]
            low, high = ((-tol.can_turn_linear_mm_s, tol.can_turn_linear_mm_s) if self.turning
                         else (-tol.can_reverse_mm_s, tol.can_forward_mm_s))
            if self.reversing:
                low, high = -22, 5
                if abs(w)>55: raise StopProbe('Unexpected angular feedback during supervised retreat')
            if not low <= v <= high or abs(w) > tol.can_angular_mrad_s or lateral or steering:
                raise StopProbe(f'Unhealthy execution speed feedback: v={v} mm/s, '
                    f'w={w} mrad/s, lateral={lateral}, steering={steering}, '
                    f'linear_limit=[{low},{high}] mm/s')
        else:
            can.Feedback.validate_value(can_id, value)


class ActionCanIO(can.CanIO):
    feedback_type = Feedback

    @staticmethod
    def validate_outgoing(can_id, payload):
        if can_id == 0x111 and len(payload) == 8:
            v, w, lateral, steering = struct.unpack('>hhhh', payload)
            if not lateral and not steering and payload == motion_payload(v, w):
                return
        elif can_id == 0x421 and payload == bytes([1])+bytes(7):
            return
        raise StopProbe('Disallowed execution CAN frame')


RETREAT_PAYLOAD = struct.pack('>hhhh', -10, 0, 0, 0)


class SupervisedCanIO(ActionCanIO):
    def validate_outgoing(self, can_id, payload):
        if can_id == 0x111 and self.feedback.reversing and payload == RETREAT_PAYLOAD:
            return
        super().validate_outgoing(can_id, payload)


class CommandWatchdog:
    """Hard faults latch. Optional early braking requires a new planner handshake."""
    def __init__(self, io, *, early_brake=False):
        self.io = io
        self.early_brake = early_brake
        self.braked = self.inhibited = False
        self.brake_count = 0
        self.lock, self.quit = threading.Lock(), threading.Event()
        self.tick = time.monotonic()
        self.reason = None
        self.worker = threading.Thread(target=self._watch, daemon=True)

    def start(self): self.worker.start()

    def trip(self, reason):
        with self.lock:
            self.reason = self.reason or reason
            self.io.send(0x111, motion_payload(0, 0))

    def _check_gap(self):
        # Called under the TX lock. Only an independent zero already sent
        # within the original deadline buys time for the main thread to wake.
        gap = time.monotonic()-self.tick
        if not 0 <= gap <= (.20 if self.braked else .10):
            self.reason = self.reason or 'Independent command watchdog expired'
        elif self.early_brake and gap >= .070 and not self.braked and not self.reason:
            try:
                self.io.send(0x111, motion_payload(0, 0))
            except Exception:
                self.reason = 'Early zero transmission failed'
                return
            if time.monotonic()-self.tick > .10:
                self.reason = 'Independent command watchdog expired'
                return
            self.braked = self.inhibited = True
            self.brake_count += 1

    def send(self, v, w, *, resume=False, retreat=False):
        """Return False when a late tick was replaced by a zero command."""
        with self.lock:
            if self.reason: raise StopProbe(self.reason)
            self._check_gap()
            if self.inhibited and not self.braked and (v or w):
                self.reason = self.reason or 'Motion requested before replanning after early brake'
            if self.reason:
                self.io.send(0x111, motion_payload(0, 0))
                raise StopProbe(self.reason)
            replaced = self.braked
            if replaced:
                v = w = 0
            if retreat and not replaced:
                if (v,w)!=(-10,0) or not isinstance(self.io,SupervisedCanIO):
                    raise StopProbe('Unapproved reverse command')
                self.io.feedback.reversing = True
                self.io.send(0x111, RETREAT_PAYLOAD)
            else:
                self.io.send(0x111, motion_payload(v, w))
            self.tick = time.monotonic()
            self.braked = False
            if resume and not replaced and not (v or w):
                self.inhibited = False
            return not replaced

    def _watch(self):
        tripped = None
        while not self.quit.wait(.01 if self.early_brake and not self.braked else .02):
            with self.lock:
                was_braked = self.braked
                self._check_gap()
                if was_braked and not self.reason:
                    try: self.io.send(0x111, motion_payload(0, 0))
                    except Exception: self.reason = 'Early zero transmission failed'
                if self.reason:
                    tripped = time.monotonic() if tripped is None else tripped
                    try: self.io.send(0x111, motion_payload(0, 0))
                    except Exception: pass  # Main finally still records stop verification.
                    if time.monotonic()-tripped > 3.: return

    def close(self):
        self.quit.set()
        if self.worker.is_alive(): self.worker.join(timeout=.3)


def execute_action(request, io, sensors, watchdog, *, cancelled=lambda: False, motion_profile='strict'):
    """Stop first; only then emit a success receipt backed by environment pose."""
    receipt = {k: request[k] for k in ('task_token', 'request_id', 'action')}
    receipt.update(status='failed', stopped=False, pose_source='lidar')
    receipt['motion_profile'] = motion_profile
    guard = None
    try:
        pose = sensors.pose()
        io.feedback.check(time.monotonic(), stationary=True, commanded=True)
        io.feedback.turning = request['action'] in (2, 3)
        guard = ActionGuard(request, pose, io.feedback.wheels(), time.monotonic(), motion_profile=motion_profile)
        while True:
            tick = time.monotonic()
            if cancelled() or io.cancelled: raise StopProbe('Task cancelled')
            io.receive(0)
            io.feedback.check(time.monotonic(), commanded=True)
            pose = sensors.pose()
            command, measured = guard.command(pose, io.feedback.wheels(), time.monotonic())
            receipt['measurement'] = measured
            if command == (0, 0): break
            sensors.check(pose, command)
            if cancelled() or io.cancelled: raise StopProbe('Task cancelled before TX')
            watchdog.send(*command)
            time.sleep(max(0., .02-(time.monotonic()-tick)))
    except Exception as exc:
        receipt['error'] = type(exc).__name__+': '+str(exc)
        watchdog.trip(receipt['error'])
    finally:
        # Deliberately stop the watchdog before the bounded stop helper; no
        # nonzero sender remains and the helper supplies its own zero stream.
        watchdog.close()
        stopped = can.stop_and_check(io)
        io.feedback.turning = False
        receipt['stop'] = stopped
        receipt['stopped'] = stopped['stationary_feedback_verified']
    try:
        if 'error' in receipt or not receipt['stopped'] or guard is None:
            raise StopProbe(receipt.get('error', 'CAN stop not verified'))
        first = sensors.pose()
        receipt['measurement'] = guard.final(first, time.monotonic())
        started = time.monotonic()
        while time.monotonic()-started < .5:
            if cancelled() or io.cancelled: raise StopProbe('Cancelled during stop verification')
            io.receive(.02)
            io.feedback.check(time.monotonic(), stationary=True)
            current = sensors.pose(); validate_pose(current, time.monotonic())
            d = relative_motion(first, current)
            if (d['displacement_m'] > guard.tolerance.stop_translation_m
                    or abs(d['angle_deg']) > guard.tolerance.stop_angle_deg):
                raise StopProbe('Environmental stop not verified')
        receipt.update(status='completed', environmental_stop_verified=True)
    except Exception as exc:
        receipt['error'] = str(exc)
    receipt['stamp_ns'] = time.time_ns()
    return receipt


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--continuous', action='store_true')
    p.add_argument('--smooth-tracking', action='store_true')
    p.add_argument('--dynamic-obstacles', action='store_true')
    p.add_argument('--visual-recovery', action='store_true')
    p.add_argument('--async-can-receive', action='store_true')
    p.add_argument('--body-planning', action='store_true')
    p.add_argument('--compact-body', action='store_true')
    p.add_argument('--blind-zone-free', action='store_true')
    p.add_argument('--near-free-m',type=float,default=0.)
    p.add_argument('--unknown-pivot',action='store_true')
    p.add_argument('--supervised-retreat', action='store_true')
    p.add_argument('--recovery-seconds', type=int, choices=(3,6,12), default=3)
    p.add_argument('--defer-can-until-hold', action='store_true',
                   help='Wait for the task planner to accept observation zero before opening CAN')
    p.add_argument('--navigation-session', action='store_true',
                   help='Whole-task profile: at most 64 actions, 6 m and 840 s')
    p.add_argument('--motion-profile', choices=tuple(MOTION_TOLERANCES), default='strict')
    p.add_argument('--localization-source', choices=('lidar','rgbd'), default='lidar')
    p.add_argument('--task-token', type=int)
    p.add_argument('--sensor-directory', type=Path)
    p.add_argument('--calibration', type=Path)
    p.add_argument('--laser-self-mask', type=Path)
    p.add_argument('--collision-source', choices=('rgbd-lidar','lidar-plane','rgbd-grid'), default='lidar-plane')
    p.add_argument('--measured-unknown', action='store_true')
    p.add_argument('--scan-profile', choices=('front150','full','rgbd_grid'), default='front150')
    p.add_argument('--initial-clearance-m', type=float, default=0.,
                   help='Explicit operator-checked clearance around the starting body, laser-plane mode only')
    p.add_argument('--output', type=Path)
    p.add_argument('--allow-diagnostic-calibration', action='store_true')
    p.add_argument('--padding', type=float, default=.20)
    p.add_argument('--max-actions', type=int, default=1)
    distance = p.add_mutually_exclusive_group()
    distance.add_argument('--max-forward-m', type=float, default=.25)
    distance.add_argument('--no-distance-limit', dest='max_forward_m', action='store_const', const=None,
                          help='Keep measuring travel without a cumulative distance stop in continuous pure RGB-D')
    turn = p.add_mutually_exclusive_group()
    turn.add_argument('--max-turn-deg', type=float, default=18.)
    turn.add_argument('--no-turn-limit', dest='max_turn_deg', action='store_const', const=None,
                      help='Record cumulative turns without a turn budget in pure RGB-D navigation')
    p.add_argument('--seconds', type=float, default=45.)
    args = p.parse_args(argv)
    args.continuous_padding = .02 if args.continuous and args.motion_profile == 'navigation' else .04
    if args.localization_source == 'rgbd':
        if not args.continuous or args.motion_profile != 'navigation':
            p.error('Direct visual pose requires continuous navigation')
        args.continuous_padding = .04
    if args.execute and (not args.task_token or args.task_token <= 0 or any(v is None for v in
                        (args.sensor_directory, args.output))
                        or (args.collision_source == 'rgbd-lidar' and args.calibration is None)):
        p.error('--execute needs token, sensor directory, new output and camera calibration for RGB-D collision')
    grid=args.collision_source=='rgbd-grid'
    if (args.async_can_receive or args.recovery_seconds>3) and not (
            grid and args.visual_recovery and args.measured_unknown):
        p.error('Extended recovery requires camera-only clearance and visual recovery')
    if args.compact_body and not args.body_planning:
        p.error('Compact body requires RGB-D body planning')
    if args.blind_zone_free and not args.body_planning:
        p.error('Blind zone handling requires body planning')
    if not 0. <= args.near_free_m <= .30 or ((args.near_free_m or args.unknown_pivot)
                                            and not args.blind_zone_free):
        p.error('Near-field exceptions require blind-zone handling and at most 30 cm of base coverage')
    if args.body_planning and not (grid and args.measured_unknown):
        p.error('Revised body profile needs the measured RGB-D grid')
    if args.supervised_retreat and not (args.body_planning and args.visual_recovery and args.async_can_receive):
        p.error('Supervised retreat requires the revised RGB-D profile and async CAN')
    if args.measured_unknown and not grid:
        p.error('Measured unknown cells require the camera-only collision grid')
    if grid or args.scan_profile=='rgbd_grid':
        if not (grid and args.scan_profile=='rgbd_grid' and args.localization_source=='rgbd'
                and args.continuous and args.navigation_session and args.smooth_tracking
                and args.defer_can_until_hold and args.motion_profile=='navigation' and args.dynamic_obstacles
                and args.initial_clearance_m==.4 and args.padding==.08 and args.laser_self_mask is None):
            p.error('RGB-D grid requires a dedicated camera-only session with inspected clearance')
        args.continuous_padding=args.padding
    if args.initial_clearance_m and not grid and args.collision_source != 'lidar-plane':
        p.error('Starting clearance only applies to explicit laser-plane mode')
    if not grid and args.motion_profile == 'navigation' and (args.scan_profile != 'front150' or args.collision_source != 'lidar-plane'):
        p.error('Navigation tolerance requires front150 laser localization and collision checking')
    if not grid and args.continuous and (not args.navigation_session or args.collision_source != 'lidar-plane' or args.scan_profile != 'front150'):
        p.error('Continuous execution requires the bounded front150 navigation session')
    if args.defer_can_until_hold and not args.continuous:
        p.error('Deferred CAN startup needs a continuous planner')
    if args.smooth_tracking and (not args.continuous or args.motion_profile != 'navigation'):
        p.error('Smooth tracking requires continuous navigation')
    if args.dynamic_obstacles and (not args.continuous or args.motion_profile != 'navigation'):
        p.error('Observed obstacle clearing requires continuous navigation')
    if args.visual_recovery and not (args.smooth_tracking and args.dynamic_obstacles and args.localization_source == 'rgbd'):
        p.error('Timed recovery requires smooth adaptive direct RGB-D')
    limits = (64, 6., 720., 840.) if args.navigation_session else (8, 1., 90., 50.)
    if args.max_turn_deg is None:
        if not (grid and args.continuous and args.navigation_session):
            p.error('--no-turn-limit requires a continuous pure RGB-D navigation session')
    elif not 0 <= args.max_turn_deg <= limits[2]:
        p.error('Invalid cumulative turn limit')
    if args.max_forward_m is None:
        if not (grid and args.continuous and args.navigation_session):
            p.error('--no-distance-limit requires a continuous pure RGB-D navigation session')
    elif not 0 <= args.max_forward_m <= limits[1]:
        p.error('Invalid cumulative distance limit')
    if not (1 <= args.max_actions <= limits[0]
            and 1 <= args.seconds <= limits[3] and .08 <= args.padding <= .30
            and 0 <= args.initial_clearance_m <= .4):
        p.error('Finite action/session limits exceeded')
    return args


def check_starting_footprint(io, sensors, cancelled, allow_grid_wait):
    """A late first map may recover while CAN is still passive."""
    deadline=time.monotonic()+3.
    pose_wait=PoseBacklogWait()
    while True:
        if cancelled(): raise StopProbe('Cancelled before enable')
        io.feedback.check(time.monotonic(),stationary=True)
        try:
            pose=sensors.pose()
            validate_pose(pose,time.monotonic())
            sensors.check(pose,(0,0))
            return
        except PoseTimingError as exc:
            if not allow_grid_wait or not exc.transient or time.monotonic()>=deadline: raise
            if not isinstance(exc,GridTimingError):
                pose_wait.hold(exc,time.monotonic())
            io.receive(.02)


def wait_initial_hold(node, args, cancelled):
    """Keep the CAN socket closed through model startup and first inference."""
    from plan_env.msg import ContinuousRoute
    topic = '/real_world/objectnav/route'
    received = threading.Event()
    state = dict(error=None, stamp=None)

    def route(msg):
        if not msg.episode_token:
            return  # Initial observation not yet applied by the mapper.
        if (msg.episode_token != args.task_token or msg.header.frame_id != 'world'
                or msg.mode != 0):
            state['error'] = 'Unexpected route before initial stationary handshake'
        elif msg.reason == 'waiting_for_trigger':
            state['stamp'] = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        else:
            return
        received.set()

    sub = node.create_subscription(ContinuousRoute, topic, route, 1)
    try:
        (args.output/'standby.json').write_text(json.dumps(dict(
            task_token=args.task_token, can_open=False, stamp_ns=time.time_ns()))+'\n')
        deadline = time.monotonic()+60.
        while not cancelled():
            if time.monotonic() >= deadline:
                raise StopProbe('Initial stationary route timeout')
            if not received.wait(.05):
                continue
            if state['error']:
                raise StopProbe(state['error'])
            if (node.count_publishers(topic) != 1 or
                    not 0 <= time.time_ns()-state['stamp'] <= 300_000_000):
                raise StopProbe('Stale or ambiguous initial stationary route')
            return
        raise StopProbe('Cancelled before opening CAN')
    finally:
        node.destroy_subscription(sub)


def main(argv=None):
    args = arguments(argv)
    if not args.execute:
        print(json.dumps(dict(mode='offline-plan', continuous=args.continuous, opens_device=False, starts_motion=False,
            smooth_tracking=args.smooth_tracking, pose_source=args.localization_source,
            dynamic_obstacles=args.dynamic_obstacles,
            action_geometry='forward 0.25 m / left or right 18 deg', max_linear_m_s=.03,
            max_angular_rad_s=.1, max_actions=args.max_actions, max_turn_deg=args.max_turn_deg,
            deadline_s=args.seconds,
            requires_observed_floor=args.collision_source!='lidar-plane',
            collision_source=args.collision_source, initial_clearance_m=args.initial_clearance_m, blind_zone_free=args.blind_zone_free,
            compact_body=args.compact_body,near_free_m=args.near_free_m,unknown_pivot=args.unknown_pivot,
            scan_profile=args.scan_profile, continuous_padding_m=args.continuous_padding,
            motion_profile=args.motion_profile, motion_tolerance=asdict(MOTION_TOLERANCES[args.motion_profile]),
            no_can_pose_fallback=True)))
        return 0
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String, Empty
    from .action_sensors import ActionSensors
    from .can_odometry import interface_info
    from .tracer_turn_10deg import require_idle_commands
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(task_token=args.task_token, continuous=args.continuous, receipts=[], completed=False,
        smooth_tracking=args.smooth_tracking,
        motion_profile=args.motion_profile, motion_tolerance=asdict(MOTION_TOLERANCES[args.motion_profile]),
        pose_source=args.localization_source, can_role='fault_checks_only', dynamic_obstacles=args.dynamic_obstacles,
        visual_recovery=args.visual_recovery,
        collision_source=args.collision_source, initial_clearance_m=args.initial_clearance_m, blind_zone_free=args.blind_zone_free,
        compact_body=args.compact_body,near_free_m=args.near_free_m,unknown_pivot=args.unknown_pivot,
        scan_profile=args.scan_profile, continuous_padding_m=args.continuous_padding,
        limits=dict(max_actions=args.max_actions, max_forward_m=args.max_forward_m,
                    max_turn_deg=args.max_turn_deg, seconds=args.seconds, padding_m=args.padding),
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in Path(__file__).parent.glob('*.py')})
    io = sensors = node = watchdog = can_lock = None
    executor_thread = None
    stop_event = threading.Event()
    request_lock = threading.Lock()
    pending = []
    handlers = {}
    try:
        # Keep this lock until final stop verification and socket closure.
        can_lock = (Path(tempfile.gettempdir())/'apexnav-tracer-can0.lock').open('a')
        fcntl.flock(can_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        can.validate_interface(interface_info()); require_idle_commands()
        if args.collision_source!='rgbd-grid':
            sensors = ActionSensors(args.sensor_directory, args.calibration,
                allow_diagnostic=args.allow_diagnostic_calibration, padding=args.padding,
                self_mask=args.laser_self_mask, collision_source=args.collision_source,
                initial_clearance=args.initial_clearance_m, scan_profile=args.scan_profile,
                continuous_padding=args.continuous_padding, localization_source=args.localization_source,
                dynamic_obstacles=args.dynamic_obstacles)
            report['laser_self_mask_sha256'] = sensors.self_mask.sha256 if sensors.self_mask is not None else None
            sensors.start()
        for sig in (signal.SIGINT, signal.SIGTERM):
            handlers[sig] = signal.signal(sig, lambda *_: stop_event.set())
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('environment_action_executor')
        if args.collision_source=='rgbd-grid':
            from .rgbd_grid_navigation import GridSensors
            sensors=GridSensors(args.sensor_directory,measured_unknown=args.measured_unknown,
                                body_planning=args.body_planning,blind_zone_free=args.blind_zone_free,
                                compact_body=args.compact_body,near_free_m=args.near_free_m,
                                unknown_pivot=args.unknown_pivot)
            sensors.start(node)
            report['initial_front_clearance_m']=.6
        pub = node.create_publisher(String, '/real_world/objectnav/action_receipt', 10)
        def request(msg):
            try:
                data = json.loads(msg.data)
                with request_lock:
                    if pending or data.get('task_token') != args.task_token: raise StopProbe('Concurrent or wrong-task request')
                    pending.append(data)
            except Exception:
                stop_event.set()
        if not args.continuous:
            node.create_subscription(String, '/real_world/objectnav/action_request', request, 10)
        for topic in ('/real_world/objectnav/stop', '/traj_server/stop'):
            node.create_subscription(Empty, topic, lambda _: stop_event.set(), 10)
        # Separate ROS callback thread keeps stop messages responsive while
        # the main thread executes a bounded physical action.
        executor_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        executor_thread.start()
        started = time.monotonic()
        def cancelled():
            return (stop_event.is_set() or not rclpy.ok() or not executor_thread.is_alive()
                    or time.monotonic()-started >= args.seconds)
        if args.defer_can_until_hold:
            wait_initial_hold(node, args, cancelled)
            report['initial_hold_wait_s'] = time.monotonic()-started
            can.validate_interface(interface_info())
        if cancelled(): raise StopProbe('Cancelled before opening CAN')
        io = SupervisedCanIO() if args.supervised_retreat else ActionCanIO()
        io.feedback.motion_profile = args.motion_profile
        passive_start = time.monotonic()
        while time.monotonic()-passive_start < 2.:
            if cancelled(): raise StopProbe('Cancelled before enable')
            io.receive(.02)
        check_starting_footprint(io,sensors,cancelled,args.visual_recovery and args.collision_source=='rgbd-grid')
        if cancelled(): raise StopProbe('Cancelled before enable')
        io.send(0x111, motion_payload(0, 0))
        if io.feedback.latest[0x211][0][1] == 0:
            io.send(0x421, bytes([1])+bytes(7))
            enabled = time.monotonic()
            while io.feedback.latest[0x211][0][1] != 1:
                if cancelled() or time.monotonic()-enabled > .8:
                    raise StopProbe('CAN control mode acknowledgement missing')
                io.send(0x111, motion_payload(0, 0)); io.receive(.02)
                io.feedback.check(time.monotonic(), stationary=True)
        (args.output/'ready.json').write_text(json.dumps(dict(task_token=args.task_token,
            ready=True, stamp_ns=time.time_ns()))+'\n')
        if args.continuous:
            from .continuous_executor import run_stream
            report['continuous_metrics'] = run_stream(node, args, io, sensors, cancelled)
            report['completed'] = stop_event.is_set() and time.monotonic()-started < args.seconds
        else:
            previous_id, used_forward, used_turn = 0, 0., 0.
            while not cancelled():
                tick = time.monotonic()
                io.receive(0); io.feedback.check(time.monotonic(), stationary=True, commanded=True)
                pose = sensors.pose(); validate_pose(pose, time.monotonic())
                with request_lock: item = pending[0] if pending else None
                if item is not None:
                    item = validate_request(item, args.task_token, previous_id, time.time_ns())
                    used_forward += item['forward_m']; used_turn += abs(math.degrees(item['yaw_rad']))
                    if (len(report['receipts']) >= args.max_actions or used_forward > args.max_forward_m+1e-9
                            or used_turn > args.max_turn_deg+1e-9
                            or time.monotonic()+item['max_duration_s']+2 > started+args.seconds):
                        raise StopProbe('Approved action/session budget exceeded')
                    watchdog = CommandWatchdog(io); watchdog.start()
                    receipt = execute_action(item, io, sensors, watchdog, cancelled=cancelled, motion_profile=args.motion_profile)
                    report['receipts'].append(receipt); previous_id = item['request_id']
                    with request_lock: pending.clear()
                    pub.publish(String(data=json.dumps(receipt)))
                    if receipt['status'] != 'completed': raise StopProbe(receipt.get('error', 'Action failed'))
                    if len(report['receipts']) == args.max_actions: break
                else:
                    io.send(0x111, motion_payload(0, 0))
                    time.sleep(max(0., .02-(time.monotonic()-tick)))
            report['completed'] = bool(report['receipts']) and all(r['status']=='completed' for r in report['receipts'])
        report['task_navigation_success'] = False  # A bounded action receipt is not semantic arrival.
    except Exception as exc:
        report['error'] = type(exc).__name__+': '+str(exc)
    finally:
        if watchdog is not None: watchdog.close()
        if io is not None:
            report['final_stop'] = can.stop_and_check(io)
            if not report['final_stop']['stationary_feedback_verified']: report['completed'] = False
            io.sock.close()
            (args.output/'can-events.json').write_text(json.dumps(io.events)+'\n')
        if sensors is not None: sensors.close()
        if can_lock is not None: can_lock.close()
        if node is not None:
            rclpy.shutdown()
            if executor_thread is not None: executor_thread.join(timeout=1)
            node.destroy_node()
        for sig, handler in handlers.items(): signal.signal(sig, handler)
        (args.output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report))
    return 0 if report.get('completed') else 1


if __name__ == '__main__': raise SystemExit(main())
