#!/usr/bin/env python3
"""One supervised Tracer Mini AGX-v2 100 mm probe; default is offline only.

This is hardware bring-up, not the semantic-v2 navigation adapter. Wire layout:
AgileX ugv_sdk/src/protocol_v2/{agilex_protocol_v2.h,agilex_msg_parser_v2.c};
Tracer Mini manual tables 3.1, 3.3, 3.4 and 3.9. All wire integers are big endian.
No ROS node, sudo, interface configuration, persistent sender or automatic retry.
"""
import argparse
import fcntl
import hashlib
import json
import select
import signal
import socket
import struct
import subprocess
import tempfile
import time
from pathlib import Path

PERIOD = 0.02
MAX_SPEED_MM_S = 30
TARGET_MM = 100
TIMEOUT_S = 8.0
STOP_TIMEOUT_S = 3.0
FRESH_S = 0.25
REQUIRED = (0x211, 0x221, 0x311)
WIRE = struct.Struct('=IB3x8s')


class StopProbe(RuntimeError):
    pass


class QueuedCanFrame(StopProbe):
    """Expired RX data. Never admissible as feedback for a command or stop."""


def motion_payload(speed_mm_s):
    if type(speed_mm_s) is not int or not 0 <= speed_mm_s <= MAX_SPEED_MM_S:
        raise ValueError('Only integer forward speeds from 0 to 30 mm/s are allowed')
    return struct.pack('>hhhh', speed_mm_s, 0, 0, 0)


def delta32(value, origin):
    return (value - origin + 2**31) % 2**32 - 2**31


class Feedback:
    def __init__(self):
        self.latest = {}
        self.previous_odom = None
        self.last_motion_stamp = None

    @staticmethod
    def moving(value):
        linear, angular, _, _ = value
        return abs(linear) > 5 or abs(angular) > 20

    @staticmethod
    def validate_value(can_id, value):
        if can_id == 0x211:
            state, mode, battery, errors, _, _ = value
            if state != 0 or errors != 0 or not 225 <= battery <= 300:
                raise StopProbe('Unhealthy chassis state, fault or battery voltage')
            if mode not in (0, 1):
                raise StopProbe('Chassis is not in the required control mode')
        elif can_id == 0x221:
            linear, angular, lateral, steering = value
            if not -5 <= linear <= 50 or abs(angular) > 100 or lateral or steering:
                raise StopProbe('Unexpected speed, rotation or non-differential feedback')

    def update(self, can_id, payload, stamp):
        if can_id & 0xE0000000:
            raise StopProbe('CAN error, remote or extended frame')
        if can_id in (0x111, 0x421):
            raise StopProbe('Another CAN control sender detected')
        if can_id not in REQUIRED:
            return
        if len(payload) != 8:
            raise StopProbe('Unexpected feedback DLC')
        if can_id == 0x211:
            value = struct.unpack('>BBHHBB', payload)
        elif can_id == 0x221:
            value = struct.unpack('>hhhh', payload)
        else:
            value = struct.unpack('>ii', payload)
            if self.previous_odom is not None:
                old, then = self.previous_odom
                dt = stamp - then
                if dt < 0 or any(abs(delta32(v, o)) > 200 * dt + 5
                                 for v, o in zip(value, old)):
                    raise StopProbe('Odometry jump or timestamp regression')
            self.previous_odom = value, stamp
        self.validate_value(can_id, value)
        if can_id == 0x221 and self.moving(value):
            # Keep brief motion even if receive() drains a later zero in the same tick.
            self.last_motion_stamp = stamp
        self.latest[can_id] = value, stamp

    def check(self, now, *, commanded=False, stationary=False):
        for can_id in REQUIRED:
            if can_id not in self.latest or not 0 <= now - self.latest[can_id][1] <= FRESH_S:
                raise StopProbe(f'Missing/stale feedback 0x{can_id:03x}')
        self.validate_value(0x211, self.latest[0x211][0])
        self.validate_value(0x221, self.latest[0x221][0])
        if commanded and self.latest[0x211][0][1] != 1:
            raise StopProbe('Chassis is not in the required control mode')
        if stationary and self.moving(self.latest[0x221][0]):
            raise StopProbe('Chassis is not stationary')

    def wheels(self):
        return self.latest[0x311][0]


class DistanceGuard:
    def __init__(self, origin, now):
        self.origin = origin
        self.started = now
        self.last_progress = now
        self.best = 0.0

    def command(self, wheels, now):
        if now - self.started >= TIMEOUT_S:
            raise StopProbe('8-second movement deadline exceeded')
        left, right = [delta32(v, o) for v, o in zip(wheels, self.origin)]
        if min(left, right) < -3:
            raise StopProbe('Reverse displacement detected')
        if abs(left - right) > 15 or max(left, right) > 115:
            raise StopProbe('Wheel disagreement or distance overshoot')
        distance = (left + right) / 2
        if distance >= TARGET_MM:
            return 0, distance
        if distance >= self.best + 1:
            self.best, self.last_progress = distance, now
        if now - self.last_progress > 1.5:
            raise StopProbe('No forward progress; no automatic retry')
        speed = 8 if distance >= 90 else 15 if distance >= 70 else MAX_SPEED_MM_S
        return speed, distance


def validate_interface(info):
    data = info.get('linkinfo', {}).get('info_data', {})
    modes = json.dumps(data.get('ctrlmode', [])).upper().replace('_', '-')
    if (info.get('ifname') != 'can0' or 'UP' not in info.get('flags', [])
            or info.get('linkinfo', {}).get('info_kind') != 'can'
            or data.get('state') != 'ERROR-ACTIVE'
            or data.get('bittiming', {}).get('bitrate') != 500000
            or 'LISTEN-ONLY' in modes or 'LOOPBACK' in modes):
        raise StopProbe('can0 must already be UP, 500000 bit/s, ERROR-ACTIVE, normal mode')


class CanIO:
    feedback_type = Feedback

    def __init__(self):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
            # Linux SO_TIMESTAMPNS_OLD: signed native time_t pair on this 64-bit host.
            self.sock.setsockopt(socket.SOL_SOCKET, 35, 1)
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
            self.sock.setsockopt(socket.SOL_CAN_RAW, getattr(socket, 'CAN_RAW_ERR_FILTER', 2),
                                 struct.pack('=I', 0x1FFFFFFF))
            self.sock.bind(('can0',))
            self.sock.setblocking(False)
        except BaseException:
            self.sock.close()
            raise
        self.feedback = self.feedback_type()
        self.events = []
        self.cancelled = False

    @staticmethod
    def validate_outgoing(can_id, payload):
        if can_id == 0x111:
            speed, angular, lateral, steering = struct.unpack('>hhhh', payload)
            if payload != motion_payload(speed) or angular or lateral or steering:
                raise StopProbe('Disallowed motion frame')
        elif can_id != 0x421 or payload != bytes([1]) + bytes(7):
            raise StopProbe('Disallowed control frame')

    def send(self, can_id, payload):
        self.validate_outgoing(can_id, payload)
        packet = WIRE.pack(can_id, len(payload), payload)
        if self.sock.send(packet) != WIRE.size:
            raise StopProbe('Incomplete CAN transmission')
        self.events.append({'t': time.monotonic(), 'direction': 'tx',
                            'id': can_id, 'data': payload.hex()})

    def receive(self, wait=PERIOD):
        if not select.select([self.sock], [], [], wait)[0]:
            return
        for _ in range(512):
            try:
                packet, ancillary, flags, _ = self.sock.recvmsg(WIRE.size, 128)
            except BlockingIOError:
                return
            if len(packet) != WIRE.size or flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                raise StopProbe('Truncated CAN message')
            now = time.monotonic()
            stamps = [struct.unpack('@ll', data[:16]) for level, kind, data in ancillary
                      if level == socket.SOL_SOCKET and kind == 35 and len(data) >= 16]
            if len(stamps) != 1:
                raise StopProbe('Missing kernel receive timestamp')
            seconds, nanos = stamps[0]
            age = time.time() - (seconds + nanos / 1e9)
            can_id, length, data = WIRE.unpack(packet)
            if length > 8:
                raise StopProbe('Invalid classic CAN DLC')
            payload = data[:length]
            if age > .10:
                self.events.append({'t': now, 'direction': 'rx_expired', 'id': can_id,
                                    'data': payload.hex(), 'kernel_age_s': age})
                raise QueuedCanFrame('Queued/stale CAN message')
            if not -.01 <= age <= .10:
                raise StopProbe('Invalid/future CAN receive timestamp')
            self.events.append({'t': now, 'direction': 'rx', 'id': can_id,
                                'data': payload.hex(), 'kernel_age_s': age})
            self.feedback.update(can_id, payload, now - max(age, 0))
        raise StopProbe('CAN backlog exceeded bounded receive loop')


def stop_and_check(io):
    errors = []
    still_since = None
    start = time.monotonic()
    require_after = start
    expired = 0
    previous = None
    while time.monotonic() - start < STOP_TIMEOUT_S:
        tick = time.monotonic()
        try:
            io.send(0x111, motion_payload(0))
            # Only in this zero-only phase, drain an expired prefix faster
            # than it arrives. Bound both work and time before the next zero.
            wait = PERIOD
            for _ in range(64):
                try:
                    io.receive(wait)
                    break
                except QueuedCanFrame as exc:
                    expired += 1
                    errors.append(str(exc))
                    still_since = previous = None
                    require_after = time.monotonic()
                    if require_after-tick >= .005:
                        raise
                    wait = 0
            else:
                raise StopProbe('Expired CAN backlog persists during stop')
            io.feedback.check(time.monotonic(), stationary=True)
            wheels = io.feedback.wheels()
            if any(io.feedback.latest[k][1] < require_after for k in REQUIRED):
                still_since = previous = None
            elif previous is None or any(abs(delta32(v, o)) > 2 for v, o in zip(wheels, previous)):
                still_since = time.monotonic()
                previous = wheels
        except Exception as exc:
            errors.append(str(exc))
            still_since = None
            previous = None
        time.sleep(max(0.0, PERIOD - (time.monotonic() - tick)))
        if (time.monotonic() - start >= 1.0 and still_since is not None
                and time.monotonic() - still_since >= 0.3):
            break
    verified = still_since is not None and time.monotonic() - still_since >= 0.3
    return {'stationary_feedback_verified': verified, 'errors': sorted(set(errors)),
            'expired_frames_during_stop': expired,
            'zero_command_duration_s': time.monotonic() - start}


def run_probe(io):
    report = {'completed': False, 'nonzero_command_sent': False}
    activated = False
    try:
        # Pure reception first: require healthy, fresh, stationary feedback.
        until = time.monotonic() + 3
        while time.monotonic() < until:
            if io.cancelled:
                raise StopProbe('Cancelled before motion')
            io.receive()
        io.feedback.check(time.monotonic(), stationary=True)
        activated = True  # All subsequent exit paths send bounded zero commands.
        io.send(0x111, motion_payload(0))
        if io.feedback.latest[0x211][0][1] == 0:
            io.send(0x421, bytes([1]) + bytes(7))
        until = time.monotonic() + 1
        while time.monotonic() < until:
            if io.cancelled:
                raise StopProbe('Cancelled during zero-speed setup')
            tick = time.monotonic()
            io.send(0x111, motion_payload(0))
            io.receive()
            io.feedback.check(time.monotonic(), stationary=True)
            time.sleep(max(0.0, PERIOD - (time.monotonic() - tick)))
        io.feedback.check(time.monotonic(), commanded=True, stationary=True)
        guard = DistanceGuard(io.feedback.wheels(), time.monotonic())
        report['origin_wheel_mm'] = list(guard.origin)
        previous_tick = time.monotonic()
        while True:
            tick = time.monotonic()
            if io.cancelled or tick - previous_tick > 0.10:
                raise StopProbe('Cancelled or control loop delayed over 100 ms')
            previous_tick = tick
            io.receive(0)
            io.feedback.check(time.monotonic(), commanded=True)
            speed, distance = guard.command(io.feedback.wheels(), time.monotonic())
            report['estimated_distance_mm'] = distance
            if speed == 0:
                report['completed'] = True
                break
            io.send(0x111, motion_payload(speed))
            report['nonzero_command_sent'] = True
            time.sleep(max(0.0, PERIOD - (time.monotonic() - tick)))
    except Exception as exc:
        report['error'] = type(exc).__name__ + ': ' + str(exc)
    finally:
        if activated:
            report['stop'] = stop_and_check(io)
            if not report['stop']['stationary_feedback_verified']:
                report['completed'] = False
            if 'origin_wheel_mm' in report and 0x311 in io.feedback.latest:
                report['final_wheel_delta_mm'] = [delta32(v, o) for v, o in
                                                zip(io.feedback.wheels(), report['origin_wheel_mm'])]
                report['final_estimated_distance_mm'] = sum(report['final_wheel_delta_mm']) / 2
                if (min(report['final_wheel_delta_mm']) < -3
                        or max(report['final_wheel_delta_mm']) > 115
                        or abs(report['final_wheel_delta_mm'][0]
                               - report['final_wheel_delta_mm'][1]) > 15):
                    report.update(completed=False, error='Final odometry exceeded probe limits')
        else:
            report['stop'] = {'not_activated': True}
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='Actually run this one 100 mm probe')
    parser.add_argument('--output', type=Path, help='A new local directory; mandatory with --execute')
    args = parser.parse_args(argv)
    if not args.execute:
        print(json.dumps({'mode': 'offline-plan', 'target_mm': TARGET_MM,
                          'max_speed_mm_s': MAX_SPEED_MM_S, 'timeout_s': TIMEOUT_S,
                          'forward_payload_hex': motion_payload(30).hex(),
                          'no_can_socket_opened': True}, indent=2))
        return 0
    if args.output is None:
        parser.error('--execute requires --output pointing to a new local directory')
    args.output.mkdir(parents=True, exist_ok=False)
    report = {'target_mm': TARGET_MM, 'max_speed_mm_s': MAX_SPEED_MM_S,
              'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'interface_reconfigured': False, 'ground_distance_independently_measured': False}
    io = None
    old_handlers = {}
    try:
        with (Path(tempfile.gettempdir()) / 'apexnav-tracer-can0.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            info = json.loads(subprocess.check_output(
                ['ip', '-j', '-details', 'link', 'show', 'can0'], timeout=3))[0]
            report['interface_before'] = info
            validate_interface(info)
            # Do not coexist with known ROS/SDK command publishers.
            for p in Path('/proc').glob('[0-9]*/cmdline'):
                try:
                    names = {Path(s.decode(errors='replace')).name for s in p.read_bytes().split(b'\0') if s}
                except (OSError, ProcessLookupError):
                    continue
                if names & {'tracer_base_node', 'traj_server', 'exploration_node', 'teleop_twist_keyboard'}:
                    raise StopProbe('Existing robot command process detected')
            io = CanIO()
            def cancel(signum, frame):
                io.cancelled = True
            for signum in (signal.SIGINT, signal.SIGTERM):
                old_handlers[signum] = signal.signal(signum, cancel)
            report.update(run_probe(io))
    except Exception as exc:
        report.update(completed=False, error=type(exc).__name__ + ': ' + str(exc))
    finally:
        if io is not None:
            io.sock.close()
            (args.output / 'can-events.json').write_text(json.dumps(io.events, indent=2))
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)
        (args.output / 'summary.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))
    return 0 if report.get('completed') else 1


if __name__ == '__main__':
    raise SystemExit(main())
