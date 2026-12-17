"""Independent collision worker over finite ProbeSensors output; no devices/TX."""
import copy
import json
import math
from pathlib import Path
import threading
import time
from urllib.request import urlopen

import numpy as np

from .action_execution import ObservedFloor, LaserPlane, StopProbe, PoseTimingError, PoseBacklogWait, validate_pose
from .environment_pose import EnvironmentReceiver
from .laser_tracking import LaserTracker
from .laser_sector import mapping_ranges
from .sensor_geometry import CameraMount, read_snapshot
from .target_perception import quaternion_matrix, rectify_rgbd


def dense_points(depth, intrinsic, rotation, translation):
    """Every valid depth pixel, unlike the 4,000-point semantic crop helper."""
    valid = np.isfinite(depth) & (depth >= .15) & (depth <= 4.9)
    yy, xx = np.nonzero(valid)
    z = depth[yy, xx]
    camera = np.column_stack(((xx-intrinsic[0, 2])*z/intrinsic[0, 0],
                              (yy-intrinsic[1, 2])*z/intrinsic[1, 1], z))
    return camera@rotation.T+translation


class ActionSensors:
    def __init__(self, directory, calibration, *, allow_diagnostic=False, padding=.1, self_mask=None,
                 collision_source='rgbd-lidar', initial_clearance=0., scan_profile='full',
                 continuous_padding=.04):
        if scan_profile not in ('full', 'front150'):
            raise ValueError('Unknown laser scan profile')
        self.directory = Path(directory)
        if collision_source not in ('rgbd-lidar', 'lidar-plane'):
            raise ValueError('Unknown collision source')
        self.collision_source = collision_source
        self.scan_profile = scan_profile
        if not .02 <= continuous_padding <= padding:
            raise ValueError('Continuous mounting margin must be at least 2 cm and within normal padding')
        self.continuous_padding = continuous_padding
        self.mount = (CameraMount.from_dict(json.loads(Path(calibration).read_text()), allow_diagnostic)
                      if collision_source == 'rgbd-lidar' else None)
        # Estimated camera fore/aft placements disagree by ~16 cm. Until a new
        # calibrated mount exists, never silently use a 10 cm error allowance.
        if self.mount is not None and self.mount.diagnostic_only and padding < .20:
            raise ValueError('Diagnostic camera mounting needs at least 20 cm padding')
        self.laser_mount = json.loads((self.directory/'laser-mount.json').read_text())
        from .laser_self_mask import LaserSelfMask
        self.self_mask = LaserSelfMask(self_mask, self.laser_mount) if self_mask is not None else None
        self.receiver = EnvironmentReceiver(self.directory/'environment-pose.json')
        extents = (dict(left_extent=self.self_mask.left_extent_m,right_extent=self.self_mask.right_extent_m)
                   if self.self_mask is not None else {})
        self.scene = (LaserPlane(padding=padding, initial_clearance=initial_clearance,**extents)
                      if collision_source == 'lidar-plane' else ObservedFloor(padding=padding,**extents))
        self.lock, self.quit = threading.Lock(), threading.Event()
        self.error = self.frame_session = self.latest = None
        self.last_frame = self.last_scan = -1
        self.worker = None

    def start(self):
        self.worker = threading.Thread(target=self._run, daemon=True)
        self.worker.start()

    def _run(self):
        pending = None
        pose_wait = PoseBacklogWait()
        try:
            while not self.quit.is_set():
                try:
                    self.receiver.sample()
                except PoseTimingError as exc:
                    if self.collision_source != 'lidar-plane': raise
                    pose_wait.hold(exc, time.monotonic())
                    # Keep the old timestamp; the controller sends zero until
                    # a fresh matched scan arrives, never dead-reckons the gap.
                    self.quit.wait(.01)
                    continue
                if self.scan_profile == 'front150' and (
                        self.receiver.status.get('source') != 'lidar'
                        or self.receiver.status.get('scan_profile') != 'front150'):
                    raise StopProbe('Front150 requires matching laser pose history profile/source')
                snapshot = getattr(self.receiver, 'snapshot', None)
                data = (snapshot if isinstance(snapshot, dict) and 'scan' in snapshot
                        else json.loads((self.directory/'laser-scan.json').read_text()))
                if data['session_id'] != self.receiver.session:
                    raise StopProbe('Laser collision/localization sessions differ')
                scan, pose, meta = data['scan'], data['pose'], data['metadata']
                if (data.get('scan_profile', 'full') != self.scan_profile
                        or pose.get('scan_profile', 'full') != self.scan_profile):
                    raise StopProbe('Collision/localization laser scan profiles differ')
                if self.scan_profile == 'front150' and pose.get('source') != 'lidar':
                    raise StopProbe('Front150 control requires laser localization')
                LaserTracker(meta)  # Recheck the physical scanner/angular contract.
                try:
                    validate_pose(pose, time.monotonic())
                except PoseTimingError as exc:
                    if self.collision_source != 'lidar-plane': raise
                    pose_wait.hold(exc, time.monotonic())
                    self.quit.wait(.01)
                    continue
                if (scan['index'] != pose['sequence']
                        or scan['receive_wall_s'] != pose['receive_wall_s']
                        or scan['receive_monotonic_s'] != pose['receive_monotonic_s']):
                    raise StopProbe('Collision scan/pose identity mismatch')
                if not 0 <= time.time()-scan['receive_wall_s'] <= .25:
                    raise StopProbe('Collision scan expired')
                pose_wait.clear()
                if scan['index'] < self.last_scan:
                    raise StopProbe('Collision scan sequence regressed')
                if scan['index'] > self.last_scan:
                    ranges, valid = mapping_ranges(scan['ranges_mm'], meta, self.laser_mount, self.scan_profile)
                    if ranges.shape != (682,) or not np.isfinite(ranges).all():
                        raise StopProbe('Invalid raw scan shape/ranges')
                    # Invalid/error/no-return beams are NOT free. Actual returns
                    # down to 20 mm remain obstacles (localization filters at 30 cm).
                    if self.self_mask is not None:
                        valid &= ~self.self_mask.excluded(scan['ranges_mm'])
                    angles = meta['angle_min_rad']+np.arange(len(ranges))*meta['angle_increment_rad']
                    if self.collision_source == 'lidar-plane':
                        scene = copy.copy(self.scene)
                        scene.update_scan(ranges, angles, valid, self.laser_mount, pose, scan['receive_wall_s'])
                        with self.lock:
                            self.scene = scene
                            self.latest = copy.deepcopy(pose)
                        self.last_scan = scan['index']
                        continue
                    points = np.column_stack((ranges[valid]*np.cos(angles[valid]), ranges[valid]*np.sin(angles[valid])))
                    yaw = self.laser_mount['yaw_rad']; c, s = math.cos(yaw), math.sin(yaw)
                    points = points@np.array([[c, s], [-s, c]])+self.laser_mount['translation_m'][:2]
                    yaw = pose['yaw_rad']; c, s = math.cos(yaw), math.sin(yaw)
                    points = points@np.array([[c, s], [-s, c]])+pose['xy_m']
                    scene = copy.copy(self.scene)
                    scene.update_laser(points, scan['receive_wall_s'])
                    with self.lock: self.scene = scene
                    self.last_scan = scan['index']
                if self.collision_source != 'lidar-plane':
                    with self.lock: self.latest = copy.deepcopy(self.receiver.status)
                if self.collision_source == 'lidar-plane':
                    self.quit.wait(.01)
                    continue
                with urlopen('http://127.0.0.1:8765/snapshot.npz', timeout=.2) as reply:
                    raw = reply.read(4_000_001)
                if len(raw) > 4_000_000:
                    raise StopProbe('Oversized collision RGB-D')
                frame = read_snapshot(raw, time.time())
                if self.frame_session is not None and frame['session_id'] != self.frame_session:
                    raise StopProbe('Collision camera session changed')
                self.frame_session = frame['session_id']
                if frame['frame_number'] < self.last_frame:
                    raise StopProbe('Collision camera frame regressed')
                if pending is None and frame['frame_number'] > self.last_frame:
                    pending = frame
                if pending is not None:
                    if time.time()-pending['depth_stamp'] > .5:
                        raise StopProbe('Collision exposure not covered by fresh pose')
                    try:
                        _, x, y, yaw, _, _ = self.receiver.sample(pending['depth_stamp'])
                    except LookupError:
                        pass  # Keep this exposure until a real later pose arrives.
                    else:
                        rgb, depth = rectify_rgbd(pending['rgb'], pending['depth'], pending['intrinsic'], pending['distortion'])
                        t, q = self.mount.world_pose(x, y, yaw)
                        # Full resolution: striding can erase a thin chair leg.
                        points = dense_points(depth, pending['intrinsic'], quaternion_matrix(q), t)
                        scene = copy.copy(self.scene)
                        scene.update_depth(points, pending['depth_stamp'])
                        with self.lock: self.scene = scene
                        self.last_frame = pending['frame_number']; pending = None
                self.quit.wait(.03)
        except Exception as exc:
            with self.lock: self.error = type(exc).__name__+': '+str(exc)

    def pose(self):
        with self.lock:
            error, pose = self.error, copy.deepcopy(self.latest)
        if error: raise StopProbe(error)
        if pose is None: raise LookupError('Waiting for collision/localization worker')
        return pose

    def check(self, pose, command):
        with self.lock:
            if self.error: raise StopProbe(self.error)
            scene = self.scene
        return scene.check(pose, command, time.time())

    def checked_continuous_command(self, pose, command):
        # The normal 8 cm margin is a comfort band. The continuous recovery
        # profile still requires all observed cells under the full installed
        # footprint plus the configured mounting margin; unknown remains blocked.
        from .action_execution import CollisionBlocked
        with self.lock:
            if self.error: raise StopProbe(self.error)
            scene = self.scene
        if self.collision_source != 'lidar-plane' or self.scan_profile != 'front150':
            raise StopProbe('Continuous clearance requires front150 laser plane')
        try:
            scene.check(pose, command, time.time())
            return command
        except CollisionBlocked:
            # Check the command we will actually send, including its shorter
            # swept arc. A fast proposed command need not force a full stop.
            slow = (min(command[0], 15), max(-50, min(50, command[1])))
            hard = copy.copy(scene)
            hard.padding = self.continuous_padding
            hard.check(pose, slow, time.time())
            return slow

    def close(self):
        self.quit.set()
        if self.worker is not None: self.worker.join(timeout=1.)
