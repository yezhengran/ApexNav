"""Finite front-150 laser localization recording; optional RGB-D object images.

No CAN sender. --record still requires a fresh experiment readiness confirmation.
"""
import argparse
import json
from pathlib import Path
import signal
import time

from .probe_sensors import ProbeSensors
from .laser_registration import POLICIES


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--record', action='store_true')
    p.add_argument('--output', type=Path)
    p.add_argument('--scans', type=int, choices=(50, 600, 9000), default=50)
    p.add_argument('--with-camera', action='store_true')
    p.add_argument('--assist-calibration', type=Path, help='Optional RGB-D relative motion for sparse laser scans')
    p.add_argument('--visual-calibration', type=Path, help='Direct RGB-D odometry, raw laser collision scans only')
    p.add_argument('--allow-diagnostic-calibration', action='store_true')
    p.add_argument('--registration-profile', choices=tuple(POLICIES), default='front150_relaxed')
    p.add_argument('--adaptive-keyframes', action='store_true')
    p.add_argument('--select-frames', action='store_true')
    p.add_argument('--visual-recovery', action='store_true')
    p.add_argument('--robust-visual', action='store_true')
    p.add_argument('--rgbd-interval-ms', type=int, choices=(100,200), default=100)
    args = p.parse_args(argv)
    if (args.visual_recovery or args.robust_visual or args.rgbd_interval_ms != 100) and not (args.visual_calibration and args.select_frames):
        p.error('Recovery and decimation require direct adaptive RGB-D')
    if args.select_frames and (args.scans != 9000 or args.registration_profile != 'front150_navigation'):
        p.error('Frame selection requires whole-task navigation')
    if args.assist_calibration and not args.with_camera:
        p.error('--assist-calibration requires --with-camera')
    if args.visual_calibration and (not args.with_camera or args.scans != 9000 or args.assist_calibration
            or args.adaptive_keyframes or args.registration_profile != 'front150_navigation'):
        p.error('Direct RGB-D requires the navigation camera and collision-only laser')
    if args.adaptive_keyframes and (args.scans < 600 or args.registration_profile != 'front150_navigation'):
        p.error('Adaptive keyframes require the bounded front150 navigation profile')
    if not args.record:
        print(json.dumps(dict(starts_motion=False, opens_device=False, scan_profile='front150',
            localization_source='rgbd' if args.visual_calibration else 'lidar', rgbd_assist=bool(args.assist_calibration),
            camera_role='object_detection_and_depth', occupancy_source='rgbd' if args.visual_calibration else 'lidar',
            scans=args.scans, starts_camera=args.with_camera if args.record else False,
            registration_profile=args.registration_profile, adaptive_keyframes=args.adaptive_keyframes,
            select_frames=args.select_frames, visual_recovery=args.visual_recovery,
            robust_visual=args.robust_visual, rgbd_interval_ms=args.rgbd_interval_ms)))
        return 0
    if args.output is None: p.error('--record requires a new --output directory')
    mount = None
    calibration = args.assist_calibration or args.visual_calibration
    if calibration:
        import cv2
        from .sensor_geometry import CameraMount
        cv2.setNumThreads(3 if args.visual_calibration and args.select_frames else 1)
        mount = CameraMount.from_dict(json.loads(calibration.read_text()), args.allow_diagnostic_calibration)
    args.output.mkdir(parents=True, exist_ok=False)
    sensors = ProbeSensors(args.output, revolution=args.scans == 600, navigation=args.scans == 9000, close_revolution=False,
        resolve_small_cycles=True, allow_resolution_fallback=True,
        max_keyframe_scans=10 if args.scans >= 600 else 0, scan_profile='front150',
        registration_profile=args.registration_profile, assist_mount=mount if args.assist_calibration else None,
        visual_mount=mount if args.visual_calibration else None,
        adaptive_keyframes=args.adaptive_keyframes, select_frames=args.select_frames,
        visual_recovery=args.visual_recovery, robust_visual=args.robust_visual, rgbd_interval_ms=args.rgbd_interval_ms)
    cancelled = False
    failure = None
    def stop(*_):
        nonlocal cancelled
        cancelled = True
        if sensors.laser is not None and sensors.laser.poll() is None:
            sensors.laser.send_signal(signal.SIGINT)
    handlers = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        # Validate the reviewed finite driver before opening either sensor.
        sensors.validate_laser_binary()
        if args.with_camera: sensors.start_camera()
        sensors.start_laser()
        while sensors.laser.poll() is None and not cancelled:
            time.sleep(.05)
    except Exception as exc:
        failure = type(exc).__name__+': '+str(exc)
    finally:
        result = sensors.close()
        for s, h in handlers.items(): signal.signal(s, h)
    result.update(starts_motion=False, cancelled=cancelled, camera_enabled=args.with_camera)
    if failure:
        result['errors'].append(failure)
        result['completed'] = False
    if not args.with_camera:
        result['completed'] = (not result['errors'] and result['laser_poses']+result['laser_skipped'] == args.scans
                               and result['laser_summary'] is not None)
    (args.output/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))
    return 0 if result['completed'] and not cancelled else 1


if __name__ == '__main__': raise SystemExit(main())
