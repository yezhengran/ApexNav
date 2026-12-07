#!/usr/bin/env python3
"""One supervised positive-yaw Tracer Mini probe; offline plan by default.

No ROS subscription, planner, retries, automatic return turn or privilege changes.
Uses the manual's 269 mm track to cross-check angular feedback against both wheels.
This is an interface calibration, not obstacle avoidance or a navigation CAN bridge.
"""
import argparse
import fcntl
import hashlib
import json
import math
import signal
import struct
import tempfile
import time
from pathlib import Path

from . import tracer_move_10cm as forward
from .can_odometry import interface_info

StopProbe = forward.StopProbe
PERIOD = forward.PERIOD
TARGET_RAD = math.radians(10)
MAX_ANGULAR_MRAD_S = 100
TRACK_MM = 269.0
TIMEOUT_S = 4.0
MAX_COMMAND_RAD = math.radians(12)
WHEEL_ORDERS = ('left-right', 'right-left')


def motion_payload(angular_mrad_s):
    if type(angular_mrad_s) is not int or not 0 <= angular_mrad_s <= MAX_ANGULAR_MRAD_S:
        raise ValueError('Only integer positive yaw from 0 to 100 mrad/s is allowed')
    return struct.pack('>hhhh', 0, angular_mrad_s, 0, 0)


class TurnFeedback(forward.Feedback):
    def __init__(self):
        super().__init__()
        self.angle_rad = 0.0
        self.previous_angular = None

    @staticmethod
    def validate_value(can_id, value):
        if can_id == 0x221:
            linear, angular, lateral, steering = value
            if abs(linear) > 20 or abs(angular) > 180 or lateral or steering:
                raise StopProbe('Unexpected translation or angular feedback')
        else:
            forward.Feedback.validate_value(can_id, value)

    def update(self, can_id, payload, stamp):
        super().update(can_id, payload, stamp)
        if can_id == 0x221:
            angular = self.latest[can_id][0][1] / 1000.0
            if self.previous_angular is not None:
                previous, then = self.previous_angular
                dt = stamp - then
                if not 0 <= dt <= forward.FRESH_S:
                    raise StopProbe('Angular feedback timestamp regression or gap')
                self.angle_rad += (angular + previous) * dt / 2
            self.previous_angular = angular, stamp


class TurnCanIO(forward.CanIO):
    feedback_type = TurnFeedback

    @staticmethod
    def validate_outgoing(can_id, payload):
        if can_id == 0x111:
            if len(payload) != 8 or payload != motion_payload(struct.unpack('>hhhh', payload)[1]):
                raise StopProbe('Disallowed turn frame')
        elif can_id != 0x421 or payload != bytes([1]) + bytes(7):
            raise StopProbe('Disallowed control frame')


class TurnGuard:
    def __init__(self, feedback, now, wheel_order='left-right'):
        if wheel_order not in WHEEL_ORDERS:
            raise ValueError('Wheel order must explicitly be left-right or right-left')
        self.wheel_order = wheel_order
        self.origin = feedback.wheels()
        self.origin_angle = feedback.angle_rad
        self.started = self.previous_tick = self.last_progress = now
        self.previous_wheels = self.origin
        self.travel_mm = [0., 0.]
        self.command_rad = self.best = 0.
        self.previous_command = 0

    def measure(self, feedback):
        """Return both raw channels and interpreted wheels, even for an aborted turn."""
        raw = [forward.delta32(v, o) for v, o in zip(feedback.wheels(), self.origin)]
        left, right = raw if self.wheel_order == 'left-right' else raw[::-1]
        angle = feedback.angle_rad - self.origin_angle
        wheel_angle = (right - left) / TRACK_MM
        return dict(angular_feedback_deg=math.degrees(angle),
                    wheel_angle_deg=math.degrees(wheel_angle), raw_channel_delta_mm=raw,
                    wheel_delta_mm=[left, right], center_distance_mm=(left + right) / 2)

    @staticmethod
    def validate_measurement(measurement):
        left, right = measurement['wheel_delta_mm']
        angle, wheel_angle = measurement['angular_feedback_deg'], measurement['wheel_angle_deg']
        if (max(abs(left), abs(right)) > 35 or abs((left + right) / 2) > 8
                or min(angle, wheel_angle) < -1
                or max(angle, wheel_angle) > 13
                or abs(angle - wheel_angle) > 4):
            raise StopProbe('Turn direction, translation, wheel distance or angle disagreement')

    def command(self, feedback, now):
        dt = now - self.previous_tick
        if not 0 <= dt <= .10 or now - self.started >= TIMEOUT_S:
            raise StopProbe('Turn deadline or 100 ms control-loop delay exceeded')
        self.previous_tick = now
        self.command_rad += self.previous_command * dt / 1000
        if self.command_rad >= MAX_COMMAND_RAD:
            raise StopProbe('12-degree command integral budget exceeded')
        for i, (value, previous) in enumerate(zip(feedback.wheels(), self.previous_wheels)):
            self.travel_mm[i] += abs(forward.delta32(value, previous))
        self.previous_wheels = feedback.wheels()
        if max(self.travel_mm) > 40:
            raise StopProbe('Accumulated wheel travel exceeded 40 mm')
        measurement = self.measure(feedback)
        self.validate_measurement(measurement)
        # Either estimate reaching the target stops motion. Success requires both.
        progress = math.radians(max(measurement['angular_feedback_deg'], measurement['wheel_angle_deg']))
        if progress >= TARGET_RAD:
            self.previous_command = 0
            return 0, measurement
        if progress >= self.best + .002:
            self.best, self.last_progress = progress, now
        if now - self.last_progress > 1.:
            raise StopProbe('No turn progress; no automatic retry')
        self.previous_command = 50 if progress >= math.radians(7) else MAX_ANGULAR_MRAD_S
        return self.previous_command, measurement


def run_probe(io, wheel_order='left-right'):
    if wheel_order not in WHEEL_ORDERS:
        raise ValueError('Wheel order must explicitly be left-right or right-left')
    report = dict(completed=False, nonzero_command_sent=False,
                  physical_direction_independently_verified=False, wheel_order=wheel_order)
    activated, guard = False, None
    try:
        until = time.monotonic() + 3
        while time.monotonic() < until:
            if io.cancelled:
                raise StopProbe('Cancelled before motion')
            io.receive()
        io.feedback.check(time.monotonic(), stationary=True)
        activated = True
        io.send(0x111, motion_payload(0))
        if io.feedback.latest[0x211][0][1] == 0:
            io.send(0x421, bytes([1]) + bytes(7))
        until = time.monotonic() + 1
        previous_tick = time.monotonic()
        while time.monotonic() < until:
            tick = time.monotonic()
            if io.cancelled or tick - previous_tick > .10:
                raise StopProbe('Cancelled or delayed during zero-speed setup')
            previous_tick = tick
            io.send(0x111, motion_payload(0))
            io.receive()
            io.feedback.check(time.monotonic(), stationary=True)
            time.sleep(max(0., PERIOD - (time.monotonic() - tick)))
        io.feedback.check(time.monotonic(), commanded=True, stationary=True)
        guard = TurnGuard(io.feedback, time.monotonic(), wheel_order)
        report['origin_raw_channel_mm'] = list(guard.origin)
        while True:
            tick = time.monotonic()
            if io.cancelled:
                raise StopProbe('Cancelled')
            io.receive(0)
            if io.cancelled:
                raise StopProbe('Cancelled during feedback reception')
            io.feedback.check(time.monotonic(), commanded=True)
            angular, measurement = guard.command(io.feedback, time.monotonic())
            report['last_measurement'] = measurement
            if angular == 0:
                report['completed'] = True
                break
            io.send(0x111, motion_payload(angular))
            report['nonzero_command_sent'] = True
            time.sleep(max(0., PERIOD - (time.monotonic() - tick)))
    except Exception as exc:
        report['error'] = type(exc).__name__ + ': ' + str(exc)
    finally:
        if guard is not None:
            report['motion_phase_s'] = time.monotonic() - guard.started
        if activated:
            # The zero payload is identical to the proven forward probe's zero.
            report['stop'] = forward.stop_and_check(io)
            if not report['stop']['stationary_feedback_verified']:
                report['completed'] = False
        else:
            report['stop'] = {'not_activated': True}
        if guard is not None:
            report['command_integral_deg'] = math.degrees(guard.command_rad)
            try:
                final = guard.measure(io.feedback)
                report['final_measurement'] = final
                guard.validate_measurement(final)
                if min(final['angular_feedback_deg'], final['wheel_angle_deg']) < 7:
                    report['completed'] = False
                    report.setdefault('error', 'Final turn was below 7 degrees')
            except Exception as exc:
                report['completed'] = False
                report['final_measurement_error'] = str(exc)
                report.setdefault('error', str(exc))
    return report


def require_idle_commands():
    names = {'tracer_base_node', 'traj_server', 'exploration_node', 'teleop_twist_keyboard',
             'habitat_evaluation.py', 'run_batch.py'}
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().split(b'\0')
        except OSError:
            continue
        if names & {Path(s.decode(errors='replace')).name for s in args if s}:
            raise StopProbe('Existing robot command or evaluation process detected')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--wheel-order', choices=WHEEL_ORDERS, default='left-right',
                        help='Physical wheel order of 0x311 first/second int32; never auto-detected')
    args = parser.parse_args(argv)
    plan = dict(target_deg=10, direction='positive yaw / left / counterclockwise from above',
                max_angular_rad_s=.1, linear_m_s=0, motion_timeout_s=TIMEOUT_S,
                max_command_integral_deg=12, track_mm=TRACK_MM, wheel_order=args.wheel_order)
    if not args.execute:
        print(json.dumps(dict(plan, mode='offline-plan', no_can_socket_opened=True), indent=2))
        return 0
    if args.output is None:
        parser.error('--execute requires --output pointing to a new directory')
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(plan, interface_reconfigured=False, source_sha256={})
    for source in (Path(__file__), Path(forward.__file__), Path(__file__).with_name('can_odometry.py')):
        report['source_sha256'][source.name] = hashlib.sha256(source.read_bytes()).hexdigest()
    try:
        # Share the forward probe's lock, held until the socket is closed.
        with (Path(tempfile.gettempdir()) / 'apexnav-tracer-can0.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            info = interface_info()
            report['interface_before'] = info
            forward.validate_interface(info)
            require_idle_commands()
            io = TurnCanIO()
            handlers = {}
            try:
                def cancel(signum, frame):
                    io.cancelled = True
                for signum in (signal.SIGINT, signal.SIGTERM):
                    handlers[signum] = signal.signal(signum, cancel)
                report.update(run_probe(io, args.wheel_order))
            finally:
                io.sock.close()
                for signum, handler in handlers.items():
                    signal.signal(signum, handler)
                (args.output / 'can-events.json').write_text(json.dumps(io.events, indent=2))
    except Exception as exc:
        report.update(completed=False, error=type(exc).__name__ + ': ' + str(exc))
    (args.output / 'summary.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return 0 if report.get('completed') else 1


if __name__ == '__main__':
    raise SystemExit(main())
