"""Bounded stationary RGB-D/CAN recording alongside a piped finite URG capture.

Default is offline. --record runs as the normal user; the separate URG program
needs sudo until device access is configured. No motion, cloud call or TF output.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import stat
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
CAMERA_PYTHON = str(ROOT/'experiment_notes/tracer-mini-bringup-20261207/camera-venv/bin/python')
LIMIT_S = 20


def validate_laser(raw, started_wall, ended_wall, *, scan_count=50):
    """Validate complete finite acquisition, not just a successful final line."""
    rows = [json.loads(line) for line in raw.splitlines()]
    if scan_count not in (50, 600, 9000) or len(rows) != scan_count+2:
        raise ValueError('Expected metadata, bounded scans and summary')
    meta, scans, summary = rows[0], rows[1:-1], rows[-1]
    expected = dict(type='metadata', model='URG-04LX-UG01', frame='laser_unaligned',
                    count=682, scan_period_s=.1, range_min_m=.02, range_max_m=5.6,
                    starts_motion=False, time_is_synchronized=False)
    if any(meta.get(k) != v for k, v in expected.items()):
        raise ValueError('Unexpected laser metadata')
    if (not math.isclose(meta.get('angle_min_rad', 0), -340*2*math.pi/1024, abs_tol=1e-10)
            or not math.isclose(meta.get('angle_increment_rad', 0), 2*math.pi/1024, abs_tol=1e-10)):
        raise ValueError('Unexpected laser geometry')
    if (summary.get('type') != 'summary' or summary.get('completed') is not True
            or summary.get('scans') != scan_count or summary.get('stop_acknowledged') is not True
            or summary.get('sensor_idle') is not True or summary.get('signal') != 0
            or summary.get('error') is not None or summary.get('starts_motion') is not False):
        raise ValueError('Laser capture/stop/idle verification failed')
    previous = None
    for i, row in enumerate(scans):
        distances = row.get('ranges_mm', [])
        tick = row.get('sensor_ms')
        wall, mono = row.get('receive_wall_s'), row.get('receive_monotonic_s')
        if (row.get('type') != 'scan' or row.get('index') != i or len(distances) != 682
                or any(type(v) is not int or not 0 <= v <= 262143 for v in distances)
                or type(tick) is not int or not 0 <= tick < 2**24
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (wall, mono))
                or not started_wall-2 <= wall <= ended_wall+.05):
            raise ValueError('Invalid, stale or incomplete laser scan')
        if previous is not None:
            old_tick, old_wall, old_mono = previous
            if (not 50 <= (tick-old_tick) % 2**24 <= 250
                    or not 0 < wall-old_wall <= .5 or not 0 < mono-old_mono <= .5):
                raise ValueError('Discontinuous laser time')
        previous = tick, wall, mono
    return scans, summary


def overlap_count(frames, scans):
    # For stationary diagnostics only: these are receipt times, not calibrated
    # laser sampling times. No transformation or synchronized pose is inferred.
    first, last = scans[0]['receive_wall_s'], scans[-1]['receive_wall_s']
    return sum(first <= f['rgb_stamp'] <= last and first <= f['depth_stamp'] <= last
               for f in frames)


def record(output, camera_python, input_fd, track_laser=False):
    if os.geteuid() == 0:
        raise ValueError('Run recorder as normal user; sudo applies only to urg_capture')
    if not stat.S_ISFIFO(os.fstat(input_fd).st_mode):
        raise ValueError('Expected live finite URG capture on stdin pipe')
    from .can_odometry import ReceiveOnlyOdometry
    from .sensor_geometry import read_snapshot
    from .laser_tracking import LiveLaserStream

    output.mkdir(parents=True, exist_ok=False)
    (output/'frames').mkdir()
    started, wall = time.monotonic(), time.time()
    frames, odom, raw, errors = [], [], bytearray(), []
    viewer, receiver, camera_log = None, None, None
    tracking = LiveLaserStream(clock=time.monotonic) if track_laser else None
    cancelled = []
    old_handlers = {s: signal.signal(s, lambda signum, _: cancelled.append(signum))
                    for s in (signal.SIGINT, signal.SIGTERM)}
    report = dict(completed=False, starts_motion=False, cloud_api_calls=0,
                  live_laser_tracking=track_laser,
                  time_is_synchronized=False, navigation_ready=False,
                  pose_role='CAN diagnostic only; no localization or TF published',
                  source_sha256={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in [Path(__file__), ROOT/'real_world_test_example/rgbd_viewer.py',
                              ROOT/'real_world_test_example/can_odometry.py',
                              ROOT/'real_world_test_example/sensor_geometry.py',
                              ROOT/'real_world_test_example/laser_registration.py',
                              ROOT/'real_world_test_example/laser_tracking.py']})
    try:
        # Refuse to reuse another camera session or an occupied endpoint.
        with socket.socket() as check:
            check.bind(('127.0.0.1', 8765))
        receiver = ReceiveOnlyOdometry()
        receiver.start()
        camera_log = (output/'camera.log').open('w')
        viewer = subprocess.Popen([camera_python, '-m', 'real_world_test_example.rgbd_viewer',
            '--seconds', str(LIMIT_S), '--target', '桌子上的书包'], cwd=ROOT,
            stdin=subprocess.DEVNULL, stdout=camera_log, stderr=subprocess.STDOUT)
        eof, eof_at, next_camera, session, last_number, last_stamp = False, None, 0., None, -1, 0.
        with (output/'laser.jsonl').open('wb') as laser_file:
            while time.monotonic()-started < LIMIT_S:
                if cancelled:
                    raise RuntimeError('Cancelled by operator')
                if viewer.poll() is not None:
                    raise RuntimeError('Camera process exited early')
                if not eof and select.select([input_fd], [], [], 0)[0]:
                    block = os.read(input_fd, 65536)
                    if block:
                        raw.extend(block)
                        if len(raw) > 1_000_000:
                            raise ValueError('Laser stream exceeded finite capture size')
                        laser_file.write(block)
                        if tracking is not None:
                            tracking.feed(block)
                    else:
                        eof, eof_at = True, time.monotonic()
                        scans, summary = validate_laser(raw, wall, time.time())
                        report['laser_summary'] = summary
                        if tracking is not None:
                            tracking.finish()
                if tracking is not None and not eof:
                    tracking.check_fresh()
                try:
                    sample = receiver.sample()
                except LookupError:
                    if time.monotonic()-started > 3:
                        raise RuntimeError('CAN startup timed out')
                else:
                    if abs(sample[4]) > .02 or abs(sample[5]) > .03:
                        raise RuntimeError('Motion observed during stationary capture')
                    if not odom or sample[0] > odom[-1][0]:
                        odom.append(list(map(float, sample)))
                if time.monotonic() >= next_camera:
                    next_camera = time.monotonic()+.2
                    try:
                        with urlopen('http://127.0.0.1:8765/snapshot.npz', timeout=.4) as reply:
                            payload = reply.read(4_000_001)
                    except (URLError, TimeoutError):
                        if frames or time.monotonic()-started > 8:
                            raise
                    else:
                        if len(payload) > 4_000_000:
                            raise ValueError('Oversized camera payload')
                        frame = read_snapshot(payload, time.time())
                        if session is not None and frame['session_id'] != session:
                            raise ValueError('Camera session changed')
                        if frame['frame_number'] <= last_number or frame['stamp'] <= last_stamp:
                            raise ValueError('Repeated/backward camera frame')
                        session, last_number, last_stamp = frame['session_id'], frame['frame_number'], frame['stamp']
                        (output/'frames'/f'{len(frames):04d}.npz').write_bytes(payload)
                        frames.append(dict(frame_number=last_number, rgb_stamp=last_stamp,
                                           depth_stamp=frame['depth_stamp'], received_wall_s=time.time()))
                if eof and time.monotonic()-eof_at >= 1:
                    overlap = overlap_count(frames, scans)
                    report['overlapping_rgbd_frames_by_receipt_interval'] = overlap
                    if overlap < 5 or len(odom) < 10:
                        raise RuntimeError('Insufficient overlapping RGB-D / CAN; no automatic retry')
                    report['completed'] = True
                    break
                time.sleep(.02)
            else:
                raise RuntimeError('20-second capture deadline reached')
    except Exception as exc:
        errors.append(type(exc).__name__+': '+str(exc))
        report['completed'] = False
    finally:
        if receiver is not None:
            receiver.close()
        if viewer is not None and viewer.poll() is None:
            viewer.terminate()
            try:
                viewer.wait(timeout=4)
            except subprocess.TimeoutExpired:
                viewer.kill()
                errors.append('Camera required forced termination')
                report['completed'] = False
                try:
                    viewer.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    errors.append('Camera process did not exit; inspect PID '+str(viewer.pid))
        if camera_log is not None:
            camera_log.close()
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)
        report.update(camera_frames=len(frames), can_samples=len(odom), errors=errors,
                      elapsed_s=time.monotonic()-started, laser_sha256=hashlib.sha256(raw).hexdigest())
        if tracking is not None:
            (output/'live-laser-poses.json').write_text(json.dumps(tracking.records, indent=2)+'\n')
            report['tracked_laser_frames'] = len(tracking.records)
            report['laser_tracking_error'] = tracking.error
        (output/'frames.json').write_text(json.dumps(frames, indent=2)+'\n')
        (output/'can.json').write_text(json.dumps(dict(columns=['wall_s', 'x', 'y', 'yaw', 'v', 'w'],
                                                    samples=odom), indent=2)+'\n')
        (output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False))
    return 0 if report['completed'] else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record', action='store_true')
    parser.add_argument('--track-laser', action='store_true',
                        help='Calculate diagnostic laser poses live; still stationary capture only')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--camera-python', default=CAMERA_PYTHON)
    args = parser.parse_args(argv)
    if not args.record:
        print(json.dumps(dict(mode='offline-plan', opens_device=False, starts_motion=False,
                              live_laser_tracking=args.track_laser, laser_scans=50,
                              capture_deadline_s=LIMIT_S, cleanup_seconds_max=8)))
        return 0
    if args.output is None:
        parser.error('--record requires a new --output directory')
    return record(args.output, args.camera_python, sys.stdin.fileno(), args.track_laser)


if __name__ == '__main__':
    raise SystemExit(main())
