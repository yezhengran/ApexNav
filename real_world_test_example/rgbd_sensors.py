"""Owned finite RGB-D-only localization and collision mapping. No laser access."""
import argparse
import copy
import json
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
from urllib.error import URLError
from urllib.request import urlopen

import cv2
import numpy as np

from .action_execution import ObservedFloor, StopProbe, validate_pose
from .rgbd_odometry import RgbdOdometry
from .sensor_geometry import CameraMount, read_snapshot
from .target_perception import rectify_rgbd

ROOT = Path(__file__).resolve().parents[1]
CAMERA_PYTHON = ROOT/'experiment_notes/tracer-mini-bringup-20261207/camera-venv/bin/python'


class RgbdFloor(ObservedFloor):
    """Floor points supply free cells; unseen cells remain blocked.

    The sole exception is an explicitly operator-inspected starting rectangle,
    fixed in world coordinates. It does not follow the robot. Obstacles always
    override this seed, including low objects seen after moving closer.
    """
    def __init__(self, *, initial_front=0., initial_sides=0., padding=.20):
        super().__init__(padding=padding)
        if not 0 <= initial_front <= .6 or not 0 <= initial_sides <= .4:
            raise ValueError('Initial inspected clearance exceeds bounded 60/40 cm')
        self.seed = set()
        if initial_front or initial_sides:
            xx, yy = np.meshgrid(np.arange(-.21375-initial_sides, .21375+initial_front, .0125),
                np.arange(-.208-initial_sides, .208+initial_sides, .0125))
            self.seed = self.cells(np.column_stack((xx.ravel(), yy.ravel())))
            self.free = self.seed.copy()

    def cells(self, points):
        # Full-resolution depth can contain 300k points; unique packed int32
        # pairs avoids sorting 300k structured 2-column records each frame.
        values = np.floor(np.asarray(points).reshape(-1, 2)/self.resolution)
        if not np.isfinite(values).all() or np.any(np.abs(values) > 1_000_000):
            raise ValueError('Invalid RGB-D map coordinates')
        pairs = np.ascontiguousarray(values, dtype=np.int32)
        unique = np.unique(pairs.view(np.int64)).view(np.int32).reshape(-1, 2)
        return {tuple(p) for p in unique}

    def update_frame(self, frame, pose):
        _, depth = rectify_rgbd(frame['rgb'], frame['depth'], frame['intrinsic'], frame['distortion'])
        yy, xx = np.nonzero(np.isfinite(depth) & (depth >= .15) & (depth <= 4.9))
        z = depth[yy, xx]; k = frame['intrinsic']
        optical = np.column_stack(((xx-k[0, 2])*z/k[0, 0], (yy-k[1, 2])*z/k[1, 1], z))
        world = np.asarray(pose['camera_world'])
        self.update_depth(optical@world[:3, :3].T+world[:3, 3], frame['depth_stamp'])

    def check_fresh(self, now):
        if self.frame_stamp is None or not 0 <= now-self.frame_stamp <= .5:
            raise StopProbe('RGB-D collision frame expired')


class RgbdSensors:
    def __init__(self, output, calibration, *, seconds=60, initial_front=0., initial_sides=0.):
        if not 5 <= seconds <= 80:
            raise ValueError('RGB-D recording must be bounded to 5..80 seconds')
        self.output, self.seconds = Path(output), seconds
        self.mount = CameraMount.from_dict(json.loads(Path(calibration).read_text()), allow_diagnostic=True)
        self.tracker = RgbdOdometry(self.mount)
        self.scene = RgbdFloor(initial_front=initial_front, initial_sides=initial_sides)
        self.lock, self.quit = threading.Lock(), threading.Event()
        self.error = self.latest = self.frame = None
        self.worker = self.camera = self.log = None
        self.history, self.durations = [], []

    def start(self):
        if self.camera is not None:
            raise RuntimeError('No repeated RGB-D start')
        with socket.socket() as check:
            check.bind(('127.0.0.1', 8765))
        (self.output/'frames').mkdir(parents=True, exist_ok=False)
        self.log = (self.output/'camera.log').open('w')
        self.started = time.monotonic()
        self.camera = subprocess.Popen([str(CAMERA_PYTHON), '-m', 'real_world_test_example.rgbd_viewer',
            '--seconds', str(self.seconds+3), '--target', 'RGB-D定位'], cwd=ROOT,
            stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT)
        self.worker = threading.Thread(target=self._run, daemon=True)
        self.worker.start()

    def _publish(self, state):
        data = dict(state=state, source='rgbd', session_id=self.history[-1]['session_id'] if self.history else None,
                    history=self.history[-30:], error=self.error)
        tmp = self.output/'environment-pose.tmp'
        tmp.write_text(json.dumps(data)+'\n')
        tmp.replace(self.output/'environment-pose.json')

    def _run(self):
        cv2.setNumThreads(1)
        session = None
        try:
            while not self.quit.is_set() and time.monotonic()-self.started < self.seconds:
                tick = time.monotonic()
                if self.camera.poll() is not None:
                    raise StopProbe('RGB-D camera process exited')
                try:
                    with urlopen('http://127.0.0.1:8765/snapshot.npz', timeout=.25) as response:
                        raw = response.read(4_000_001)
                except (URLError, TimeoutError):
                    if self.history or tick-self.started > 5:
                        raise
                    self.quit.wait(.1)
                    continue
                if len(raw) > 4_000_000:
                    raise StopProbe('Oversized RGB-D snapshot')
                frame = read_snapshot(raw, time.time())
                if session is not None and frame['session_id'] != session:
                    raise StopProbe('RGB-D camera changed during warmup')
                session = frame['session_id']
                # Exposure/depth settle before fixing the origin; no motor
                # control is permitted during this interval.
                if tick-self.started < 2.5:
                    self.quit.wait(.1)
                    continue
                pose = self.tracker.update(frame, time.time(), time.monotonic())
                scene = copy.copy(self.scene)
                scene.update_frame(frame, pose)
                if pose['matched']:
                    validate_pose(pose, time.monotonic())
                (self.output/'frames'/f'{len(self.history):04d}.npz').write_bytes(raw)
                self.history.append(pose)
                self._publish('tracking' if pose['matched'] else 'initializing')
                with self.lock:
                    self.scene, self.latest, self.frame = scene, pose, frame
                self.durations.append(time.monotonic()-tick)
                self.quit.wait(max(0., .20-(time.monotonic()-tick)))
        except Exception as exc:
            with self.lock:
                self.error = type(exc).__name__+': '+str(exc)
            self._publish('error')

    def pose(self):
        with self.lock:
            error, pose = self.error, copy.deepcopy(self.latest)
        if error:
            raise StopProbe(error)
        if pose is None or not pose['matched']:
            raise LookupError('Waiting for RGB-D localization')
        validate_pose(pose, time.monotonic())
        return pose

    def snapshot(self):
        with self.lock:
            if self.error:
                raise StopProbe(self.error)
            return copy.deepcopy(self.frame), copy.deepcopy(self.latest)

    def check(self, pose, command):
        validate_pose(pose, time.monotonic())
        with self.lock:
            if self.error:
                raise StopProbe(self.error)
            scene = self.scene
        return scene.check(pose, command, time.time())

    def close(self):
        self.quit.set()
        if self.camera is not None and self.camera.poll() is None:
            self.camera.send_signal(signal.SIGINT)
            try:
                self.camera.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.camera.kill(); self.camera.wait(timeout=2)
        if self.worker is not None:
            self.worker.join(timeout=2)
        if self.log is not None:
            self.log.close()
        (self.output/'poses.json').write_text(json.dumps(self.history)+'\n')
        np.savez(self.output/'map.npz', free=np.array(list(self.scene.free)).reshape(-1, 2),
            obstacles=np.array(list(self.scene.obstacles)).reshape(-1, 2),
            operator_seed=np.array(list(self.scene.seed)).reshape(-1, 2), resolution=self.scene.resolution)
        self._publish('stopped')
        return dict(source='rgbd', frames=len(self.history), error=self.error,
            camera_closed=self.camera is None or self.camera.poll() is not None,
            worker_closed=self.worker is None or not self.worker.is_alive(), uses_lidar=False,
            compute_p95_s=float(np.quantile(self.durations, .95)) if self.durations else None)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record', action='store_true')
    parser.add_argument('--calibration', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=int, default=15)
    args = parser.parse_args(argv)
    if not args.record:
        print(json.dumps(dict(starts_camera=False, starts_motion=False, uses_lidar=False)))
        return 0
    args.output.mkdir(parents=True, exist_ok=False)
    sensors = RgbdSensors(args.output, args.calibration, seconds=args.seconds)
    cancelled = threading.Event()
    handlers = {s: signal.signal(s, lambda *_: cancelled.set()) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        sensors.start()
        while time.monotonic()-sensors.started < args.seconds and not cancelled.is_set():
            if sensors.error:
                break
            cancelled.wait(.1)
    finally:
        result = sensors.close()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
    result.update(starts_motion=False, cancelled=cancelled.is_set())
    (args.output/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))
    return 0 if result['frames'] >= 10 and not result['error'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
