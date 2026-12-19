"""Owned finite camera/laser recording for a supervised probe; no CAN output.

Workers never hold the publication lock during I/O or registration. The caller
can therefore check stale health and stop motion even while a worker is blocked.
"""
import copy
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
import uuid
from urllib.error import URLError
from urllib.request import Request, urlopen

from .laser_tracking import LiveLaserStream
from .laser_registration import POLICIES
from .record_static_sensors import CAMERA_PYTHON, ROOT, validate_laser
from .sensor_geometry import read_snapshot, SnapshotTimingError

URG_BINARY = ROOT/'experiment_notes/tracer-mini-bringup-20261207/urg-sdk/urg_capture'
URG_SHA256 = '57b7be5564760e13f4acf7210fd597bb81f784745b69f2de7d034054b9846b94'
URG_REVOLUTION_BINARY = URG_BINARY.with_name('urg_capture_revolution')
URG_NAVIGATION_BINARY = URG_BINARY.with_name('urg_capture_navigation')
URG_SOURCE = Path(__file__).with_name('urg_capture.c')


class ProbeSensors:
    def __init__(self, output, *, resolve_small_cycles=False, revolution=False, laser_binary=None, laser_sha256=None,
                 close_revolution=None, target='实机传感器检查', allow_resolution_fallback=False,
                 max_keyframe_scans=0, scan_profile='full', navigation=False, registration_profile=None,
                 assist_mount=None, adaptive_keyframes=False, visual_mount=None, select_frames=False,
                 visual_recovery=False, rgbd_interval_ms=100, robust_visual=False, planar_odometry=False):
        self.grid_only = scan_profile=='rgbd_grid'
        if planar_odometry and not self.grid_only:
            raise ValueError('Planar RGB-D odometry requires camera-only navigation')
        self.planar_odometry = planar_odometry
        if self.grid_only and (not navigation or visual_mount is None or not select_frames or
                               assist_mount is not None or adaptive_keyframes or registration_profile):
            raise ValueError('Camera-only collection requires adaptive visual navigation')
        if scan_profile not in ('full', 'front150', 'rgbd_grid'):
            raise ValueError('Unknown laser scan profile')
        self.registration_profile = registration_profile or ('front150_relaxed' if scan_profile == 'front150' else 'strict')
        if self.registration_profile not in POLICIES:
            raise ValueError('Unknown registration profile')
        if self.registration_profile == 'front150_navigation' and scan_profile != 'front150':
            raise ValueError('Navigation registration requires front150 beams')
        self.output = output
        self.navigation = navigation
        self.revolution = revolution or navigation
        self.close_revolution = revolution if close_revolution is None else close_revolution
        self.target = target
        self.scan_count = 9000 if navigation else 600 if revolution else 50
        self.camera_seconds = 915 if navigation else 80 if revolution else 20
        self.binary = laser_binary
        self.binary_sha256 = laser_sha256
        self.session_id = uuid.uuid4().hex
        self.base_poses = []
        self.visual_segment_start = 0
        self.base_converter = None
        self.scan_profile = scan_profile
        self.laser_mount = None
        self.camera_motion = self.pose_assist = self.latest_motion = None
        self.visual = None
        self.select_frames = select_frames
        if rgbd_interval_ms not in (100,200) or ((visual_recovery or robust_visual or rgbd_interval_ms != 100)
                and not (select_frames and visual_mount is not None)):
            raise ValueError('Invalid direct RGB-D sampling profile')
        self.visual_recovery = visual_recovery
        self.robust_visual = robust_visual
        self.rgbd_interval_ms = rgbd_interval_ms
        self.camera_inputs = 0
        self.laser_skips = []
        self.visual_skips = []
        self.selection_hold = False
        if self.grid_only: self.registration_profile=None
        if select_frames and not self.grid_only and (not navigation or self.registration_profile != 'front150_navigation'):
            raise ValueError('Frame selection requires front150 navigation')
        if visual_mount is not None:
            if not self.grid_only and (not navigation or scan_profile != 'front150' or assist_mount is not None
                    or adaptive_keyframes or self.registration_profile != 'front150_navigation'):
                raise ValueError('Direct visual odometry needs independent front150 collision scans')
            from .rgbd_odometry import RgbdOdometry
            self.visual = RgbdOdometry(visual_mount, select_frames=select_frames, robust_visual=robust_visual,
                planar_odometry=planar_odometry,
                recover_gaps=self.grid_only and visual_recovery and robust_visual)
        if assist_mount is not None:
            if scan_profile != 'front150':
                raise ValueError('RGB-D assistance requires front150 tracking')
            from .rgbd_assist import CameraMotion, SparsePoseAssist
            self.camera_motion = CameraMotion(assist_mount)
            self.pose_assist = SparsePoseAssist()
        if not self.grid_only and (self.revolution or scan_profile != 'full'):
            from .environment_pose import BasePose
            mount = json.loads((Path(__file__).parent/'config/tracer_mini_laser_estimated.json').read_text())
            self.laser_mount = mount
            self.base_converter = BasePose(mount)
            (output/'laser-mount.json').write_text(json.dumps(mount, indent=2)+'\n')
        self.resolve_small_cycles = resolve_small_cycles
        self.allow_resolution_fallback = allow_resolution_fallback
        self.max_keyframe_scans = max_keyframe_scans
        self.adaptive_keyframes = adaptive_keyframes
        self.lock = threading.Lock()
        self.quit_camera = threading.Event()
        self.camera = self.laser = None
        self.camera_worker = self.laser_worker = None
        self.camera_log = self.laser_log = None
        self.frames, self.poses = [], []
        self.camera_error = self.laser_error = None
        self.laser_failures = []
        self.camera_gaps = []
        self.latest_frame = self.latest_pose = None
        self.laser_summary = None
        self.scan_snapshot = None
        self.raw = bytearray()
        self.started = time.monotonic()

    def start_camera(self):
        with socket.socket() as check:
            check.bind(('127.0.0.1', 8765))
        (self.output/'frames').mkdir()
        self.camera_log = (self.output/'camera.log').open('w')
        self.camera = subprocess.Popen([CAMERA_PYTHON, '-m', 'real_world_test_example.rgbd_viewer',
            '--seconds', str(self.camera_seconds), '--target', self.target], cwd=ROOT, stdin=subprocess.DEVNULL,
            stdout=self.camera_log, stderr=subprocess.STDOUT, start_new_session=True)
        self.camera_worker = threading.Thread(target=self._record_camera, daemon=True)
        self.camera_worker.start()

    def _record_camera(self):
        session, previous_number, previous_stamp = None, -1, 0.
        last_good = time.monotonic()
        try:
            while not self.quit_camera.is_set() and time.monotonic()-self.started < self.camera_seconds:
                processing_start = time.monotonic() if self.visual is not None else None
                if self.camera.poll() is not None:
                    raise RuntimeError('Camera process exited')
                try:
                    request = 'http://127.0.0.1:8765/snapshot.npz'
                    if self.visual is not None and self.select_frames and session is not None:
                        request = Request(request, headers={'X-After-Frame': str(previous_number)})
                    with urlopen(request, timeout=.3) as response:
                        payload = response.read(4_000_001)
                    if len(payload) > 4_000_000: raise ValueError('Oversized RGB-D')
                    frame = read_snapshot(payload, time.time())
                except (URLError, TimeoutError, SnapshotTimingError) as exc:
                    if isinstance(exc, SnapshotTimingError) and not self.navigation:
                        raise
                    if self.navigation:
                        self.camera_gaps.append(dict(wall_s=time.time(), reason=str(exc),
                            **getattr(exc, 'diagnostics', {})))
                        if time.monotonic()-last_good <= 2.:
                            self.quit_camera.wait(.05)
                            continue
                    if self.frames or time.monotonic()-self.started > 3:
                        raise
                else:
                    if (self.navigation and frame['session_id'] == session
                            and frame['frame_number'] == previous_number and frame['stamp'] == previous_stamp
                            and time.monotonic()-last_good <= 2.):
                        self.quit_camera.wait(.05)
                        continue
                    if ((session is not None and session != frame['session_id'])
                            or frame['frame_number'] <= previous_number or frame['stamp'] <= previous_stamp):
                        raise ValueError('Repeated frame or changed camera session')
                    session, previous_number, previous_stamp = frame['session_id'], frame['frame_number'], frame['stamp']
                    last_good = time.monotonic()
                    record = dict(frame_number=previous_number, rgb_stamp=previous_stamp,
                                  depth_stamp=frame['depth_stamp'])
                    self.camera_inputs += 1
                    # Exposure clock, not CPU completion time. Allow small camera jitter
                    # around 200 ms. Skipped archive frames still feed the pose solver.
                    archive = (self.rgbd_interval_ms == 100 or not self.frames or
                        frame['depth_stamp']-self.frames[-1]['depth_stamp'] >= self.rgbd_interval_ms/1000-.01)
                    if archive:
                        (self.output/'frames'/f'{len(self.frames):04d}.npz').write_bytes(payload)
                    with self.lock:
                        if archive:
                            self.frames.append(record)
                        self.latest_frame = record
                    if self.visual is not None:
                        self._record_visual_pose(frame)
                    elif self.camera_motion is not None:
                        # Work off the laser thread. Never queue images or block
                        # publication of a new tracked scan on a PnP solve.
                        processing_start = time.monotonic()
                        motion = self.camera_motion.update(frame)
                        with self.lock:
                            self.latest_motion = motion
                elapsed = time.monotonic()-processing_start if processing_start is not None else 0.
                interval = (.05 if self.select_frames else .10) if self.visual is not None else .2
                self.quit_camera.wait(max(0., interval-elapsed))
        except Exception as exc:
            with self.lock: self.camera_error = type(exc).__name__+': '+str(exc)
        finally:
            if self.visual is not None:
                self._publish_visual('error' if self.camera_error else 'stopped')

    def _record_visual_pose(self, frame):
        start = time.monotonic()
        pose = self.visual.update(frame, time.time(), start)
        if pose is None:
            reason = self.visual.skip_reason
            self.visual_skips.append(dict(frame_number=frame['frame_number'], reason=reason))
            if reason != 'cadence' and self.base_poses and self.base_poses[-1]['matched']:
                self.selection_hold = True
                self._publish_visual('tracking')
            return
        self.selection_hold = False
        ready = time.monotonic()
        pose.update(localization_mode='rgbd_direct', scan_profile=self.scan_profile,
                    adaptive_visual=self.select_frames,
                    visual_recovery=self.visual_recovery, robust_visual=self.robust_visual,
                    processing_seconds=ready-start, ready_age_s=ready-pose['exposure_monotonic_s'],
                    drive_axle_offset_m=pose['drive_axle_offset_m'] if self.grid_only else self.laser_mount['drive_axle_offset_m'])
        if (pose.get('quality') or {}).get('gap_s') is not None:
            self.visual_segment_start = len(self.base_poses)
        self.base_poses.append(pose)
        if self.visual_segment_start:
            # Persist the marker so a slower consumer cannot miss the first
            # observation after a break, even after it leaves the history.
            pose['rematch_stamp_s'] = self.base_poses[self.visual_segment_start]['exposure_wall_s']
        if pose['matched']:
            self._publish_visual('tracking')

    def _publish_visual(self, state):
        history = self.base_poses[max(self.visual_segment_start, len(self.base_poses)-10):]
        if state == 'tracking' and self.visual_segment_start and len(history) < 2:
            # Leave the old (expired) sample in place until two measured poses
            # bracket a new exposure. Never interpolate across the missing time.
            return
        temporary = self.output/'environment-pose.tmp'
        temporary.write_text(json.dumps(dict(state=state, source='rgbd', session_id=self.session_id,
            selection_hold=self.selection_hold, error=self.camera_error, history=history))+'\n')
        temporary.replace(self.output/'environment-pose.json')

    def camera_health(self):
        with self.lock:
            frame, error = self.latest_frame, self.camera_error
        if error: raise RuntimeError(error)
        if frame is None: raise LookupError('Waiting for camera')
        if self.camera is None or self.camera.poll() is not None: raise RuntimeError('Camera exited')
        now = time.time()
        if any(not 0 <= now-frame[key] <= .5 for key in ('rgb_stamp', 'depth_stamp')):
            raise RuntimeError('Camera data expired')

    def validate_laser_binary(self):
        """Resolve the finite capture mode before any device/process is opened."""
        binary = self.binary
        expected = self.binary_sha256
        if binary is None and self.revolution:
            binary = URG_NAVIGATION_BINARY if self.navigation else URG_REVOLUTION_BINARY
            manifest = json.loads(binary.with_suffix('.json').read_text())
            if manifest['source_sha256'] != hashlib.sha256(URG_SOURCE.read_bytes()).hexdigest():
                raise RuntimeError('URG source changed since reviewed build')
            expected = manifest['binary_sha256']
        elif binary is None:
            binary, expected = URG_BINARY, expected or URG_SHA256
        if expected is None or hashlib.sha256(binary.read_bytes()).hexdigest() != expected:
            raise RuntimeError('Unreviewed finite laser executable')
        return binary, expected

    def start_laser(self):
        if self.grid_only: raise RuntimeError('No laser in camera-only mode')
        if self.laser is not None: raise RuntimeError('No repeated laser start')
        binary, _ = self.validate_laser_binary()
        self.laser_log = (self.output/'laser-stderr.log').open('w')
        self.laser_started_wall = time.time()
        self.laser = subprocess.Popen(['/usr/bin/timeout', '--signal=INT', '--kill-after=2s',
            '910s' if self.navigation else '70s' if self.revolution else '15s', str(binary),
            '--capture-navigation' if self.navigation else '--capture-revolution' if self.revolution else '--capture'], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=self.laser_log, start_new_session=True)
        self.laser_worker = threading.Thread(target=self._record_laser, daemon=True)
        self.laser_worker.start()

    def _record_laser(self):
        stream = LiveLaserStream(resolve_small_cycles=self.resolve_small_cycles,
            scan_count=self.scan_count, close_revolution=self.close_revolution, keyframes=self.revolution,
            allow_resolution_fallback=self.allow_resolution_fallback,
            max_keyframe_scans=self.max_keyframe_scans, scan_profile=self.scan_profile, laser_mount=self.laser_mount,
            registration_profile=self.registration_profile, adaptive_keyframes=self.adaptive_keyframes,
            collision_only=self.visual is not None, select_frames=self.select_frames and self.visual is None)
        try:
            with (self.output/'laser.jsonl').open('wb') as saved:
                while True:
                    line = self.laser.stdout.readline(65537)
                    if not line: break
                    if len(line) > 65536 or not line.endswith(b'\n'):
                        raise ValueError('Oversized or truncated laser line')
                    self.raw.extend(line)
                    if len(self.raw) > 20_000*self.scan_count: raise ValueError('Oversized laser stream')
                    saved.write(line)
                    if stream.error is None:
                        try:
                            stream.feed(line)
                        except Exception as exc:
                            self._laser_failure(exc, 'tracking', stream.records[-1]['sequence'] if stream.records else None)
                            self._publish_state('error')
                        else:
                            if self.visual is not None and row_is_scan(line):
                                # Immutable raw scan, with its own acquisition clock.
                                # Keep this file independent of the camera pose history.
                                self.scan_snapshot = dict(session_id=self.session_id, scan_profile='front150',
                                    metadata=stream.tracker.metadata, scan=json.loads(line))
                                self._publish_state('scanning')
                            elif self.select_frames and stream.pending:
                                self.selection_hold = True
                                if self.scan_snapshot is not None:
                                    self._publish_state('tracking')
                            elif stream.records:
                                self.selection_hold = False
                                row = json.loads(line)
                                converted = None
                                if self.base_converter is not None and row_is_scan(line):
                                    converted = self.base_converter.convert(stream.records[-1])
                                    converted['scan_profile'] = self.scan_profile
                                    if self.pose_assist is not None:
                                        with self.lock:
                                            motion = self.latest_motion
                                        converted = self.pose_assist.update(converted, motion)
                                    self.base_poses.append(converted)
                                    # Only a successfully tracked, timestamp-checked scan
                                    # is exposed to the independent collision consumer.
                                    self.scan_snapshot = dict(session_id=self.session_id,
                                        metadata=stream.tracker.metadata, scan=row, pose=converted,
                                        scan_profile=self.scan_profile)
                                    # One atomic generation for pose history AND scan.
                                    # Legacy readers keep their filename without a second write.
                                    scan_file = self.output/'laser-scan.json'
                                    if not scan_file.is_symlink():
                                        scan_file.symlink_to('environment-pose.json')
                                    self._publish_state('tracking')
                                with self.lock:
                                    self.latest_pose = copy.deepcopy(converted or stream.records[-1])
                    # After tracking failure keep draining the SAME finite
                    # acquisition so QT/II can finish; never recover the pose.
            if self.raw:
                final_row = json.loads(self.raw.splitlines()[-1])
                if final_row.get('type') == 'summary':
                    (self.output/'laser-stop.json').write_text(json.dumps(final_row)+'\n')
            if stream.error is None: stream.finish()
            _, summary = validate_laser(self.raw, self.laser_started_wall, time.time(), scan_count=self.scan_count)
            with self.lock: self.laser_summary = summary
        except Exception as exc:
            self._laser_failure(exc, 'capture_finalize', stream.records[-1]['sequence'] if stream.records else None)
        finally:
            with self.lock:
                self.poses = list(stream.records)
                if self.select_frames:
                    self.laser_skips = list(stream.skipped)
            self._publish_state('stopped')

    def _laser_failure(self, exc, stage, last_sequence):
        event = dict(error=type(exc).__name__+': '+str(exc), stage=stage,
            last_valid_sequence=last_sequence, wall_s=time.time())
        with self.lock:
            self.laser_error = self.laser_error or event['error']
            self.latest_pose = None
            self.laser_failures.append(event)
        (self.output/'laser-errors.json').write_text(json.dumps(self.laser_failures, indent=2)+'\n')

    def _publish_state(self, state):
        if self.base_converter is None: return
        if self.visual is not None:
            temporary = self.output/'laser-scan.tmp'
            temporary.write_text(json.dumps(dict(self.scan_snapshot or {}, state=state,
                source='collision_only', error=self.laser_error))+'\n')
            temporary.replace(self.output/'laser-scan.json')
            return
        temporary = self.output/'environment-pose.tmp'
        data = dict(self.scan_snapshot or {})
        data.update(state=state, source='lidar', session_id=self.session_id,
                    selection_hold=self.selection_hold, error=self.laser_error, history=self.base_poses[-30:])
        temporary.write_text(json.dumps(data)+'\n')
        temporary.replace(self.output/'environment-pose.json')

    def laser_pose(self):
        with self.lock:
            pose, error = copy.deepcopy(self.latest_pose), self.laser_error
        if error: raise RuntimeError(error)
        if pose is None: raise LookupError('Waiting for laser pose')
        if not 0 <= time.monotonic()-pose['receive_monotonic_s'] <= .20:
            raise RuntimeError('Laser pose expired; no CAN fallback')
        return pose

    @staticmethod
    def _end_process(process, wait_s, errors, name):
        if process is None: return
        try:
            process.wait(timeout=wait_s)
        except subprocess.TimeoutExpired:
            # The process owns this new session; never signal unrelated jobs.
            try: os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError: pass
            try: process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                errors.append(name+' required forced group termination')
                try: os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError: pass
                try: process.wait(timeout=2)
                except subprocess.TimeoutExpired: errors.append(name+' failed to exit')
        if process.poll() not in (0, None): errors.append(name+' nonzero exit '+str(process.returncode))

    def close(self):
        errors = []
        self.quit_camera.set()
        if self.camera_worker is not None: self.camera_worker.join(timeout=1)
        if self.camera is not None and self.camera.poll() is None:
            self.camera.terminate()
        self._end_process(self.camera, 4, errors, 'camera')
        # Normal completion retains all 50 scans including the stopped tail.
        self._end_process(self.laser, 6 if self.navigation else 65 if self.revolution else 6, errors, 'laser')
        if self.laser_worker is not None: self.laser_worker.join(timeout=1)
        if any(worker is not None and worker.is_alive() for worker in (self.camera_worker, self.laser_worker)):
            errors.append('Sensor worker did not exit')
        if self.laser is not None and self.laser.stdout is not None: self.laser.stdout.close()
        for log in (self.camera_log, self.laser_log):
            if log is not None: log.close()
        with self.lock:
            if self.camera_error: errors.append(self.camera_error)
            if self.laser_failures: errors.extend(v['error'] for v in self.laser_failures)
            elif self.laser_error: errors.append(self.laser_error)
            frames, poses = list(self.frames), list(self.poses)
            summary = self.laser_summary
        (self.output/'frames.json').write_text(json.dumps(frames, indent=2)+'\n')
        (self.output/'camera-gaps.json').write_text(json.dumps(self.camera_gaps, indent=2)+'\n')
        (self.output/'laser-poses.json').write_text(json.dumps(poses, indent=2)+'\n')
        if self.base_converter is not None or self.grid_only:
            (self.output/'base-poses.json').write_text(json.dumps(self.base_poses, indent=2)+'\n')
        (self.output/'frame-selection.json').write_text(json.dumps(dict(
            visual=self.visual_skips,laser=self.laser_skips),indent=2)+'\n')
        tracked = (len(self.base_poses) >= 2 and len(self.base_poses)+len(self.visual_skips) == self.camera_inputs
                   if self.visual is not None else len(poses)+len(self.laser_skips) == self.scan_count)
        return dict(completed=not errors and len(frames) >= 5 and tracked and (self.grid_only or summary is not None),
                    camera_inputs=self.camera_inputs, rgbd_interval_ms=self.rgbd_interval_ms,
                    visual_recovery=self.visual_recovery, planar_odometry=self.planar_odometry,
                    select_frames=self.select_frames, laser_skipped=len(self.laser_skips),
                    visual_skipped=len(self.visual_skips),
                    localization_source='rgbd' if self.visual is not None else 'lidar',
                    visual_poses=len(self.base_poses) if self.visual is not None else 0,
                    resolve_small_cycles=self.resolve_small_cycles,
                    allow_resolution_fallback=self.allow_resolution_fallback,
                    max_keyframe_scans=self.max_keyframe_scans,
                    adaptive_keyframes=self.adaptive_keyframes,
                    scan_profile=self.scan_profile,
                    rgbd_assist_enabled=self.pose_assist is not None,
                    rgbd_corrections=sum(bool(p.get('rgbd_assist')) for p in self.base_poses),
                    registration_profile=self.registration_profile,
                    errors=errors, camera_frames=len(frames), laser_poses=len(poses), laser_summary=summary,
                    laser_sha256=hashlib.sha256(self.raw).hexdigest(), cloud_api_calls=0)


def row_is_scan(line):
    return json.loads(line).get('type') == 'scan'
