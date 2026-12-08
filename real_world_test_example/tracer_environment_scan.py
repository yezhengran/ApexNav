"""Single supervised left revolution using environmental base pose only.

Offline by default. No forward command, retry, return rotation or CAN fallback.
The laser collector has its own finite 60 s acquisition and 70 s timeout.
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
from . import tracer_scan as transport
from .can_odometry import interface_info
from .environment_pose import relative_motion

StopProbe = forward.StopProbe


class EnvironmentScanGuard:
    def __init__(self, feedback, pose, now):
        self.origin = pose
        self.origin_can = feedback.angle_rad
        self.previous_wheels = feedback.wheels()
        self.started = self.previous_tick = self.last_progress = now
        self.command_integral = self.best = 0.
        self.previous_command = 0
        self.travel = [0., 0.]
        self.sequence = pose['sequence']

    def measure(self, feedback, pose, now):
        if (pose.get('source') != 'lidar' or pose.get('coordinate_frame') != 'world'
                or not pose.get('matched') or pose.get('state') != 'tracking'
                or not all(math.isfinite(v) for v in [*pose['xy_m'], pose['yaw_rad']])
                or not 0 <= now-pose['receive_monotonic_s'] <= .20
                or pose['sequence'] < self.sequence):
            raise StopProbe('Environmental pose invalid/stale; no CAN fallback')
        self.sequence = pose['sequence']
        result = relative_motion(self.origin, pose)
        result.update(sequence=pose['sequence'], loop_closure=pose.get('loop_closure'),
            can_diagnostic_angle_deg=math.degrees(feedback.angle_rad-self.origin_can))
        if (not -1 <= result['angle_deg'] <= 364 or result['drive_axle_displacement_m'] > .12
                or result['displacement_m'] > .40):
            raise StopProbe('Environmental reverse, overshoot, axle drift > 12 cm or body excursion > 40 cm')
        return result

    def command(self, feedback, pose, now):
        dt = now-self.previous_tick
        if not 0 <= dt <= .10 or now-self.started >= 45:
            raise StopProbe('Control-loop delay or 45-second motion deadline')
        self.previous_tick = now
        self.command_integral += self.previous_command/1000*dt
        if self.command_integral > math.radians(420):
            raise StopProbe('Independent command budget exceeded')
        wheels = feedback.wheels()
        self.travel = [d+abs(forward.delta32(v, old)) for d, v, old in zip(self.travel, wheels, self.previous_wheels)]
        self.previous_wheels = wheels
        if max(self.travel) > 1100:
            raise StopProbe('Absolute wheel travel fault limit exceeded')
        measured = self.measure(feedback, pose, now)
        angle = measured['angle_deg']
        if angle >= 359.5:
            if measured['loop_closure'] is None:
                raise StopProbe('No observed closure to initial scan; cannot declare one revolution')
            self.previous_command = 0
            return 0, measured
        if angle >= self.best+.2:
            self.best, self.last_progress = angle, now
        if now-self.last_progress > 2:
            raise StopProbe('No environmental progress; no automatic retry')
        desired = 50 if angle >= 350 else 200
        self.previous_command = min(desired, self.previous_command+20)
        return self.previous_command, measured


class EnvironmentDistanceGuard(EnvironmentScanGuard):
    """100 mm forward completion uses observed base displacement, not wheels."""
    def measure(self, feedback, pose, now):
        measured = super().measure(feedback, pose, now)
        if (not -.01 <= measured['forward_m'] <= .115 or abs(measured['lateral_m']) > .03
                or abs(measured['angle_deg']) > 3):
            raise StopProbe('Environmental forward, lateral or heading limit exceeded')
        return measured

    def command(self, feedback, pose, now):
        dt = now-self.previous_tick
        if not 0 <= dt <= .10 or now-self.started >= 8:
            raise StopProbe('Forward loop delay or 8-second deadline')
        self.previous_tick = now
        self.command_integral += self.previous_command/1000*dt
        if self.command_integral > .15:
            raise StopProbe('Independent 15 cm command budget exceeded')
        wheels = feedback.wheels()
        self.travel = [d+abs(forward.delta32(v, old)) for d, v, old in zip(self.travel, wheels, self.previous_wheels)]
        self.previous_wheels = wheels
        if max(self.travel) > 200:
            raise StopProbe('Absolute forward wheel travel limit exceeded')
        measured = self.measure(feedback, pose, now)
        distance = measured['forward_m']
        if distance >= .098:
            self.previous_command = 0
            return 0, measured
        if distance >= self.best+.001:
            self.best, self.last_progress = distance, now
        if now-self.last_progress > 1.5:
            raise StopProbe('No observed forward progress')
        self.previous_command = min(10 if distance >= .08 else 30, self.previous_command+5)
        return self.previous_command, measured


class DistanceFeedback(turn.TurnFeedback):
    validate_value = staticmethod(forward.Feedback.validate_value)


class DistanceCanIO(forward.CanIO):
    feedback_type = DistanceFeedback


def run_scan(io, sensors, *, action='left360'):
    if action not in ('left360', 'forward10'): raise ValueError('Unsupported finite motion')
    is_turn = action == 'left360'
    payload = transport.motion_payload if is_turn else forward.motion_payload
    report = dict(completed=False, nonzero_command_sent=False, pose_source='lidar',
        rgbd_role='independent_recorded_verification', can_role='fault_check_and_diagnostics_only')
    activated, guard = False, None
    try:
        sensors.start_camera()
        started = time.monotonic()
        while time.monotonic()-started < 3:
            if io.cancelled: raise StopProbe('Cancelled during passive check')
            io.receive(.02)
        io.feedback.check(time.monotonic(), stationary=True)
        sensors.camera_health()
        activated = True
        io.send(0x111, payload(0))
        if io.feedback.latest[0x211][0][1] == 0:
            io.send(0x421, bytes([1])+bytes(7))
        sensors.start_laser()
        started = previous = time.monotonic()
        while True:
            tick = time.monotonic()
            if io.cancelled or tick-previous > .10 or tick-started > 3:
                raise StopProbe('Cancelled/delayed/missing environmental startup')
            previous = tick
            io.send(0x111, payload(0))
            io.receive(.02)
            io.feedback.check(time.monotonic(), stationary=True, commanded=True)
            sensors.camera_health()
            try: pose = sensors.laser_pose()
            except LookupError:
                time.sleep(max(0., .02-(time.monotonic()-tick)))
                continue
            if pose['sequence'] >= 8:
                if math.hypot(*pose['xy_m']) > .02 or abs(pose['yaw_rad']) > math.radians(1):
                    raise StopProbe('Stationary environmental origin unstable')
                break
            time.sleep(max(0., .02-(time.monotonic()-tick)))
        # Origin remains the first stationary frame, also used for publication
        # and closure; do not redefine the coordinate origin at motor enable.
        origin = dict(pose, xy_m=[0., 0.], yaw_rad=0.)
        guard_type = EnvironmentScanGuard if is_turn else EnvironmentDistanceGuard
        guard = guard_type(io.feedback, origin, time.monotonic())
        while True:
            tick = time.monotonic()
            if io.cancelled: raise StopProbe('Cancelled during observed turn')
            io.receive(0)
            if io.cancelled: raise StopProbe('Cancelled during CAN reception')
            io.feedback.check(time.monotonic(), commanded=True)
            sensors.camera_health()
            angular, measured = guard.command(io.feedback, sensors.laser_pose(), time.monotonic())
            report['last_measurement'] = measured
            if angular == 0:
                report['completed'] = True
                break
            io.send(0x111, payload(angular))
            report['nonzero_command_sent'] = True
            time.sleep(max(0., .02-(time.monotonic()-tick)))
    except Exception as exc:
        report['error'] = type(exc).__name__+': '+str(exc)
    finally:
        if guard is not None:
            report['motion_phase_s'] = time.monotonic()-guard.started
            report['command_integral_deg' if is_turn else 'command_integral_m'] = (
                math.degrees(guard.command_integral) if is_turn else guard.command_integral)
        report['stop'] = forward.stop_and_check(io) if activated else dict(not_activated=True)
        if activated and not report['stop']['stationary_feedback_verified']: report['completed'] = False
        if guard is not None:
            try:
                final = guard.measure(io.feedback, sensors.laser_pose(), time.monotonic())
                report['final_measurement'] = final
                if is_turn and (not 357 <= final['angle_deg'] <= 363 or final['loop_closure'] is None):
                    raise StopProbe('Final observed heading/closure outside tolerance')
                if not is_turn and not .09 <= final['forward_m'] <= .115:
                    raise StopProbe('Final observed forward distance outside tolerance')
                first = sensors.laser_pose()
                started = time.monotonic()
                while time.monotonic()-started < .5:
                    io.receive(.02)
                    io.feedback.check(time.monotonic(), stationary=True)
                    sensors.camera_health()
                    current = sensors.laser_pose()
                    delta = relative_motion(first, current)
                    if delta['displacement_m'] > .01 or abs(delta['angle_deg']) > .5:
                        raise StopProbe('Environmental pose not stationary after stop')
                report['environmental_stop_verified'] = True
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
    parser.add_argument('--action', choices=('left360', 'forward10'), default='left360')
    args = parser.parse_args(argv)
    plan = dict(target_deg=360, direction='left', max_angular_rad_s=.2, linear_m_s=0,
        motion_timeout_s=45, acquisition_s=60, process_timeout_s=85, max_drive_axle_displacement_m=.12,
        max_body_center_excursion_m=.40,
        automatic_retry=False, pose_source='lidar', can_pose_fallback=False)
    plan['action'] = args.action
    if args.action == 'forward10':
        plan.update(target_deg=0, target_m=.1, direction='forward', max_angular_rad_s=0,
                    linear_m_s=.03, motion_timeout_s=8)
    if not args.execute:
        print(json.dumps(dict(plan, mode='offline-plan', opens_device=False)))
        return 0
    if args.output is None: parser.error('--execute needs a new --output')
    from .probe_sensors import ProbeSensors, ROOT
    binary = ROOT/'experiment_notes/tracer-mini-bringup-20261207/urg-sdk/urg_capture_revolution'
    manifest = json.loads(binary.with_suffix('.json').read_text())
    if manifest['source_sha256'] != hashlib.sha256(Path(__file__).with_name('urg_capture.c').read_bytes()).hexdigest():
        raise ValueError('URG source changed since reviewed build')
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(plan, source_sha256={})
    for path in Path(__file__).parent.glob('*.py'):
        report['source_sha256'][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    try:
        with (Path(tempfile.gettempdir())/'apexnav-tracer-can0.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            report['interface_before'] = interface_info()
            forward.validate_interface(report['interface_before'])
            turn.require_idle_commands()
            io = transport.ScanCanIO() if args.action == 'left360' else DistanceCanIO()
            handlers = {}
            try:
                for sig in (signal.SIGINT, signal.SIGTERM):
                    handlers[sig] = signal.signal(sig, lambda *_: setattr(io, 'cancelled', True))
                sensors = ProbeSensors(args.output, resolve_small_cycles=True, revolution=True,
                    laser_binary=binary, laser_sha256=manifest['binary_sha256'])
                report.update(run_scan(io, sensors, action=args.action))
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
