"""Supervised 60-degree check or one-revolution scan; no translation/navigation.

The caller must keep a live mapper health record and an operator-clear swept
area. This does not infer free space from an absence of depth returns. Default
invocation is offline. All feedback/transport checks from the 10-degree probe
remain active; this separate guard provides the longer scan budgets.
"""
import argparse
import fcntl
import hashlib
import json
import math
from pathlib import Path
import signal
import struct
import tempfile
import time

from . import tracer_move_10cm as forward
from . import tracer_turn_10deg as turn
from .can_odometry import interface_info

TARGET_RAD = 2 * math.pi
TIMEOUT_S = 45.
MAX_ANGULAR_MRAD_S = 200
MAX_COMMAND_RAD = math.radians(420)
# These are experimental fault tolerances, not calibrated accuracy claims.
WHEEL_RELATIVE_TOLERANCE = .15
StopProbe = forward.StopProbe


def motion_payload(angular):
    if type(angular) is not int or not 0 <= angular <= MAX_ANGULAR_MRAD_S:
        raise ValueError('Scan permits integer positive yaw up to 200 mrad/s only')
    return struct.pack('>hhhh', 0, angular, 0, 0)


class ScanFeedback(turn.TurnFeedback):
    @staticmethod
    def validate_value(can_id, value):
        if can_id == 0x221:
            linear, angular, lateral, steering = value
            if abs(linear) > 20 or abs(angular) > 280 or lateral or steering:
                raise StopProbe('Unexpected scan translation or angular feedback')
        else:
            forward.Feedback.validate_value(can_id, value)


class ScanCanIO(forward.CanIO):
    feedback_type = ScanFeedback

    @staticmethod
    def validate_outgoing(can_id, payload):
        if can_id == 0x111:
            if len(payload) != 8 or payload != motion_payload(struct.unpack('>hhhh', payload)[1]):
                raise StopProbe('Disallowed scan frame')
        elif can_id != 0x421 or payload != bytes([1])+bytes(7):
            raise StopProbe('Disallowed control frame')


class ScanGuard:
    def __init__(self, feedback, now, target_deg=360):
        if target_deg not in (60, 360):
            raise ValueError('Only a 60-degree check or 360-degree scan is supported')
        self.target_rad = math.radians(target_deg)
        self.timeout_s = 12. if target_deg == 60 else TIMEOUT_S
        self.command_limit_rad = math.radians(80) if target_deg == 60 else MAX_COMMAND_RAD
        self.travel_limit_mm = 200 if target_deg == 60 else 950
        self.origin = self.previous_wheels = feedback.wheels()
        self.origin_angle = feedback.angle_rad
        self.started = self.previous_tick = self.last_progress = now
        self.command_rad = self.best = 0.
        self.previous_command = 0
        self.travel_mm = [0., 0.]
        self.window = (now, 0., 0.)

    def measure(self, feedback):
        raw = [forward.delta32(v, o) for v, o in zip(feedback.wheels(), self.origin)]
        # Explicit observed Tracer Mini ordering: first is right, second left.
        right, left = raw
        return dict(angle_rad=feedback.angle_rad-self.origin_angle,
                    wheel_angle_rad=(right-left)/turn.TRACK_MM,
                    center_mm=(left+right)/2, raw_channel_delta_mm=raw)

    def validate(self, measurement):
        angle, wheel = measurement['angle_rad'], measurement['wheel_angle_rad']
        if (not all(math.isfinite(measurement[k]) for k in ('angle_rad', 'wheel_angle_rad', 'center_mm'))
                or abs(measurement['center_mm']) > 20
                or min(angle, wheel) < math.radians(-1)
                or angle > self.target_rad+math.radians(5)
                or wheel > self.target_rad*(1+WHEEL_RELATIVE_TOLERANCE)+math.radians(5)
                or abs(angle-wheel) > math.radians(4) + WHEEL_RELATIVE_TOLERANCE*max(angle, 0)):
            raise StopProbe('Scan translation, reverse, overshoot or yaw disagreement')

    def command(self, feedback, now):
        dt = now-self.previous_tick
        if not 0 <= dt <= .10 or now-self.started >= self.timeout_s:
            raise StopProbe('Scan loop delay or motion deadline')
        self.previous_tick = now
        self.command_rad += self.previous_command/1000*dt
        if self.command_rad > self.command_limit_rad:
            raise StopProbe('Scan command angle budget exceeded')
        current = feedback.wheels()
        self.travel_mm = [total+abs(forward.delta32(v, old))
                         for total, v, old in zip(self.travel_mm, current, self.previous_wheels)]
        self.previous_wheels = current
        if max(self.travel_mm) > self.travel_limit_mm:
            raise StopProbe('Scan accumulated wheel travel exceeded')
        measurement = self.measure(feedback)
        self.validate(measurement)
        angle, wheel = measurement['angle_rad'], measurement['wheel_angle_rad']
        then, old_angle, old_wheel = self.window
        if now-then >= 5:
            delta_angle, delta_wheel = angle-old_angle, wheel-old_wheel
            if abs(delta_angle-delta_wheel) > math.radians(2)+WHEEL_RELATIVE_TOLERANCE*abs(delta_angle):
                raise StopProbe('Scan rolling yaw disagreement')
            self.window = now, angle, wheel
        if min(angle, wheel) >= self.best + math.radians(.2):
            self.best, self.last_progress = min(angle, wheel), now
        if now-self.last_progress > 2:
            raise StopProbe('Scan stalled; no automatic retry')
        # Chassis angular feedback is the heading reference. Wheel yaw remains
        # an independent fault check; it neither rescales nor completes heading.
        desired = 0 if angle >= self.target_rad-math.radians(.5) else (
            50 if angle >= self.target_rad-math.radians(10) else MAX_ANGULAR_MRAD_S)
        command = min(desired, self.previous_command+20)
        self.previous_command = command
        return command, measurement


def check_health(path, session, now):
    record = json.loads(path.read_text())
    if (record.get('session') != session or record.get('state') != 'mapping'
            or record.get('motion_publishers') != [] or record.get('trajectory_count') != 0):
        raise StopProbe('Scan mapper not healthy or unexpected control publisher')
    for key, limit in (('wall_time', .4), ('depth_stamp', .5), ('odom_stamp', .25), ('map_stamp', .75)):
        value = record.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or not -.02 <= now-value <= limit:
            raise StopProbe('Stale/missing scan health: '+key)
    clearance = record.get('nearest_obstacle_m')
    if type(clearance) not in (int, float) or not math.isfinite(clearance) or clearance < .40:
        raise StopProbe('Observed obstacle too close for rotation')
    return record


def run_scan(io, health, target_deg=360):
    if target_deg not in (60, 360):
        raise ValueError('Unsupported scan target')
    report = dict(completed=False, nonzero_command_sent=False,
                  heading_source='chassis_angular_feedback', wheel_yaw_role='fault_check')
    guard, activated = None, False
    try:
        started = time.monotonic()
        while time.monotonic()-started < 3:
            if io.cancelled:
                raise StopProbe('Cancelled during passive reception')
            health()
            io.receive(.02)
        io.feedback.check(time.monotonic(), stationary=True)
        health()
        activated = True
        io.send(0x421, bytes([1])+bytes(7))
        previous = started = time.monotonic()
        while time.monotonic()-started < 1:
            tick = time.monotonic()
            if io.cancelled or tick-previous > .10:
                raise StopProbe('Cancelled/delayed zero setup')
            previous = tick
            health()
            io.send(0x111, motion_payload(0))
            io.receive(.02)
            io.feedback.check(time.monotonic(), stationary=True)
            time.sleep(max(0., .02-(time.monotonic()-tick)))
        io.feedback.check(time.monotonic(), commanded=True, stationary=True)
        guard = ScanGuard(io.feedback, time.monotonic(), target_deg)
        while True:
            tick = time.monotonic()
            if io.cancelled:
                raise StopProbe('Cancelled')
            io.receive(0)
            health()
            if io.cancelled:
                raise StopProbe('Cancelled during feedback/health check')
            io.feedback.check(time.monotonic(), commanded=True)
            command, report['last_measurement'] = guard.command(io.feedback, time.monotonic())
            if command == 0:
                report['completed'] = True
                break
            io.send(0x111, motion_payload(command))
            report['nonzero_command_sent'] = True
            time.sleep(max(0., .02-(time.monotonic()-tick)))
    except Exception as exc:
        report['error'] = type(exc).__name__+': '+str(exc)
    finally:
        report['stop'] = forward.stop_and_check(io) if activated else {'not_activated': True}
        if not report['stop'].get('stationary_feedback_verified', False):
            report['completed'] = False
        if guard is not None:
            report.update(motion_phase_s=time.monotonic()-guard.started,
                          command_integral_deg=math.degrees(guard.command_rad),
                          accumulated_wheel_mm=guard.travel_mm)
            try:
                measurement = guard.measure(io.feedback)
                report['final_measurement'] = measurement
                guard.validate(measurement)
                if measurement['angle_rad'] < guard.target_rad-math.radians(3):
                    report['completed'] = False
            except Exception as exc:
                report['completed'] = False
                report['final_error'] = str(exc)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--health', type=Path)
    parser.add_argument('--session')
    parser.add_argument('--target-deg', type=int, choices=(60, 360), default=360)
    args = parser.parse_args(argv)
    report = dict(target_deg=args.target_deg, max_angular_rad_s=.2, linear_m_s=0,
                  motion_timeout_s=12. if args.target_deg == 60 else TIMEOUT_S,
                  wheel_order='right-left', max_command_integral_deg=80 if args.target_deg == 60 else 420,
                  wheel_yaw_relative_tolerance=WHEEL_RELATIVE_TOLERANCE, navigation_success=False)
    if not args.execute:
        print(json.dumps(dict(report, mode='offline-plan', opens_can=False), indent=2))
        return 0
    if not all((args.output, args.health, args.session)):
        parser.error('--execute requires new --output, live --health and unique --session')
    args.output.mkdir(parents=True, exist_ok=False)
    report['sources'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in
                         (Path(__file__), Path(forward.__file__), Path(turn.__file__))}
    io, handlers = None, {}
    try:
        with (Path(tempfile.gettempdir())/'apexnav-tracer-can0.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            forward.validate_interface(interface_info())
            health = lambda: check_health(args.health, args.session, time.time())
            health()
            io = ScanCanIO()
            for sig in (signal.SIGINT, signal.SIGTERM):
                handlers[sig] = signal.signal(sig, lambda *_: setattr(io, 'cancelled', True))
            try:
                report.update(run_scan(io, health, args.target_deg))
            finally:
                # Keep the shared CAN sender lock until the socket is closed.
                io.sock.close()
    except Exception as exc:
        report.update(completed=False, error=type(exc).__name__+': '+str(exc))
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
        if io is not None:
            (args.output/'can-events.json').write_text(json.dumps(io.events))
        (args.output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return 0 if report.get('completed') else 1


if __name__ == '__main__':
    raise SystemExit(main())
