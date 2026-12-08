"""One supervised 5- or 10-degree left turn, stopped by observed laser heading.

No navigation, translation command, automatic retry, return turn or CAN fallback.
RGB-D is recorded for independent offline comparison. Default is offline.
"""
import argparse
import fcntl
import hashlib
import json
import math
from pathlib import Path
import signal
import tempfile
import time

from . import tracer_move_10cm as forward
from . import tracer_turn_10deg as turn
from .can_odometry import interface_info

StopProbe = forward.StopProbe


class ObservationTurnGuard:
    def __init__(self, feedback, pose, now, *, target_deg=10):
        if target_deg not in (5, 10): raise ValueError('Only 5 or 10 degree probes are allowed')
        self.target_deg = target_deg
        self.origin_wheels = self.previous_wheels = feedback.wheels()
        self.origin_can_angle = feedback.angle_rad
        self.origin_pose = pose
        self.started = self.previous_tick = self.last_progress = now
        self.best = self.command_integral = 0.
        self.previous_command = 0
        self.travel = [0., 0.]
        self.previous_sequence = pose['sequence']

    def measure(self, feedback, pose, now):
        if (not pose.get('matched') or pose.get('coordinate_frame') != 'laser_unaligned'
                or len(pose['xy_m']) != 2
                or not all(math.isfinite(v) for v in [*pose['xy_m'], pose['yaw_rad'], pose['receive_monotonic_s']])
                or not 0 <= now-pose['receive_monotonic_s'] <= .20
                or pose['sequence'] < self.previous_sequence):
            raise StopProbe('Invalid, stale or backward observed pose')
        self.previous_sequence = pose['sequence']
        right, left = [forward.delta32(v, old) for v, old in zip(feedback.wheels(), self.origin_wheels)]
        measurement = dict(laser_angle_deg=math.degrees(pose['yaw_rad']-self.origin_pose['yaw_rad']),
            laser_displacement_m=math.dist(pose['xy_m'], self.origin_pose['xy_m']),
            angular_feedback_deg=math.degrees(feedback.angle_rad-self.origin_can_angle),
            wheel_angle_deg=math.degrees((right-left)/turn.TRACK_MM),
            raw_channel_delta_mm=[right, left], center_distance_mm=(right+left)/2,
            laser_sequence=pose['sequence'])
        if (not -1 <= measurement['laser_angle_deg'] <= self.target_deg+3
                or measurement['laser_displacement_m'] > .08
                or not -1 <= measurement['angular_feedback_deg'] <= 16
                or not -1 <= measurement['wheel_angle_deg'] <= 16
                or max(abs(right), abs(left)) > 40 or abs(right+left)/2 > 10):
            raise StopProbe('Observed turn/translation or CAN travel exceeded probe limits')
        return measurement

    def command(self, feedback, pose, now):
        dt = now-self.previous_tick
        if not 0 <= dt <= .10 or now-self.started >= 3.:
            raise StopProbe('Control-loop delay or 3-second motion deadline')
        self.previous_tick = now
        self.command_integral += self.previous_command/1000*dt
        if self.command_integral >= math.radians(12):
            raise StopProbe('12-degree independent command budget exceeded')
        wheels = feedback.wheels()
        self.travel = [d+abs(forward.delta32(v, old)) for d, v, old in zip(self.travel, wheels, self.previous_wheels)]
        self.previous_wheels = wheels
        if max(self.travel) > 50:
            raise StopProbe('Accumulated wheel travel exceeded 50 mm')
        measured = self.measure(feedback, pose, now)
        angle = measured['laser_angle_deg']
        if angle >= self.target_deg-.5:
            self.previous_command = 0
            return 0, measured
        if angle >= self.best+.2:
            self.best, self.last_progress = angle, now
        if now-self.last_progress > .8:
            raise StopProbe('No observed turn progress; no automatic retry')
        desired = 50 if angle >= self.target_deg-3 else 100
        self.previous_command = min(desired, self.previous_command+20)
        return self.previous_command, measured


def run_probe(io, sensors, *, target_deg=10):
    if target_deg not in (5, 10): raise ValueError('Only 5 or 10 degree probes are allowed')
    report = dict(completed=False, nonzero_command_sent=False,
                  heading_source='laser_observation', can_role='fault_check_only',
                  wheel_order='right-left', time_is_synchronized=False, navigation_ready=False)
    activated, guard = False, None
    try:
        sensors.start_camera()
        started = time.monotonic()
        while time.monotonic()-started < 3:
            if io.cancelled: raise StopProbe('Cancelled during passive checks')
            io.receive(.02)
        io.feedback.check(time.monotonic(), stationary=True)
        sensors.camera_health()
        activated = True
        io.send(0x111, turn.motion_payload(0))
        if io.feedback.latest[0x211][0][1] == 0:
            io.send(0x421, bytes([1])+bytes(7))
        started = previous = time.monotonic()
        while time.monotonic()-started < 1:
            tick = time.monotonic()
            if io.cancelled or tick-previous > .10: raise StopProbe('Cancelled/delayed zero setup')
            previous = tick
            io.send(0x111, turn.motion_payload(0))
            io.receive(.02)
            io.feedback.check(time.monotonic(), stationary=True)
            sensors.camera_health()
            time.sleep(max(0., .02-(time.monotonic()-tick)))
        io.feedback.check(time.monotonic(), stationary=True, commanded=True)
        sensors.start_laser()
        started = previous = time.monotonic()
        while True:
            tick = time.monotonic()
            if io.cancelled or tick-previous > .10 or tick-started > 2.5:
                raise StopProbe('Cancelled, delayed or missing laser startup')
            previous = tick
            io.send(0x111, turn.motion_payload(0))
            io.receive(.02)
            io.feedback.check(time.monotonic(), stationary=True, commanded=True)
            sensors.camera_health()
            try:
                pose = sensors.laser_pose()
            except LookupError:
                time.sleep(max(0., .02-(time.monotonic()-tick)))
                continue
            if pose['sequence'] >= 5:
                if pose['sequence'] > 10:
                    raise StopProbe('Too little finite laser capture remains for the probe')
                if math.hypot(*pose['xy_m']) > .02 or abs(pose['yaw_rad']) > math.radians(1):
                    raise StopProbe('Unstable observed stationary origin')
                break
            time.sleep(max(0., .02-(time.monotonic()-tick)))
        guard = ObservationTurnGuard(io.feedback, pose, time.monotonic(), target_deg=target_deg)
        while True:
            tick = time.monotonic()
            if io.cancelled: raise StopProbe('Cancelled during turn')
            io.receive(0)
            if io.cancelled: raise StopProbe('Cancelled during feedback reception')
            io.feedback.check(time.monotonic(), commanded=True)
            sensors.camera_health()
            angular, measured = guard.command(io.feedback, sensors.laser_pose(), time.monotonic())
            report['last_measurement'] = measured
            if angular == 0:
                report['completed'] = True
                break
            io.send(0x111, turn.motion_payload(angular))
            report['nonzero_command_sent'] = True
            time.sleep(max(0., .02-(time.monotonic()-tick)))
    except Exception as exc:
        report['error'] = type(exc).__name__+': '+str(exc)
    finally:
        if guard is not None:
            report.update(motion_phase_s=time.monotonic()-guard.started,
                          command_integral_deg=math.degrees(guard.command_integral))
        if activated:
            report['stop'] = forward.stop_and_check(io)
            if not report['stop']['stationary_feedback_verified']: report['completed'] = False
        else:
            report['stop'] = dict(not_activated=True)
        if guard is not None:
            try:
                measured = guard.measure(io.feedback, sensors.laser_pose(), time.monotonic())
                report['final_measurement'] = measured
                if not target_deg-3 <= measured['laser_angle_deg'] <= target_deg+3:
                    raise StopProbe('Final observed angle outside target +/- 3 degrees')
            except Exception as exc:
                report['completed'] = False
                report['final_observation_error'] = str(exc)
        report['sensors'] = sensors.close()
        if not report['sensors']['completed']: report['completed'] = False
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--target-deg', type=int, choices=(5, 10), default=10)
    parser.add_argument('--resolve-small-cycles', action='store_true',
                        help='Opt in to bounded sub-mm repeated ICP cycle termination')
    args = parser.parse_args(argv)
    plan = dict(target_deg=args.target_deg, direction='left', max_angular_rad_s=.1, linear_m_s=0,
                motion_timeout_s=3, command_budget_deg=12, automatic_retry=False,
                resolve_small_cycles=args.resolve_small_cycles)
    if not args.execute:
        print(json.dumps(dict(plan, mode='offline-plan', opens_device=False)))
        return 0
    if args.output is None: parser.error('--execute requires a new --output directory')
    from .probe_sensors import ProbeSensors
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(plan, source_sha256={})
    for name in ('tracer_laser_turn.py', 'probe_sensors.py', 'laser_tracking.py', 'laser_registration.py',
                 'tracer_move_10cm.py', 'tracer_turn_10deg.py', 'can_odometry.py', 'rgbd_viewer.py',
                 'sensor_geometry.py', 'record_static_sensors.py', 'urg_capture.c'):
        path = Path(__file__).with_name(name)
        report['source_sha256'][name] = hashlib.sha256(path.read_bytes()).hexdigest()
    try:
        with (Path(tempfile.gettempdir())/'apexnav-tracer-can0.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            info = interface_info(); forward.validate_interface(info)
            report['interface_before'] = info
            turn.require_idle_commands()
            io = turn.TurnCanIO()
            handlers = {}
            try:
                for sig in (signal.SIGINT, signal.SIGTERM):
                    handlers[sig] = signal.signal(sig, lambda *_: setattr(io, 'cancelled', True))
                report.update(run_probe(io, ProbeSensors(args.output,
                    resolve_small_cycles=args.resolve_small_cycles), target_deg=args.target_deg))
            finally:
                io.sock.close()
                for sig, handler in handlers.items(): signal.signal(sig, handler)
                (args.output/'can-events.json').write_text(json.dumps(io.events, indent=2)+'\n')
    except Exception as exc:
        report.update(completed=False, error=type(exc).__name__+': '+str(exc))
    (args.output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report))
    return 0 if report.get('completed') else 1


if __name__ == '__main__':
    raise SystemExit(main())
