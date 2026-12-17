"""Metric visual odometry from RGB-D only, without wheel/laser pose priors.

ORB correspondences, independent forward/reverse PnP, measured-depth checks,
and bounded keyframes. Optional selection waits briefly for missing support.
No guessed motion, automatic new origin or loop closure.
"""
import math
from pathlib import Path

import cv2
import numpy as np

from .sensor_geometry import read_snapshot
from .target_perception import quaternion_matrix
from .environment_pose import ADAPTIVE_VISUAL_AGE_MS


class RgbdRejected(ValueError):
    pass


class InsufficientView(RgbdRejected):
    """An exposure lacks support. No pose has been committed for it."""


def image_selection(frame, last_stamp):
    """Cheap selection before descriptor extraction, in exposure time."""
    d = frame['depth'][::6, ::6]
    valid = np.isfinite(d) & (d >= .2) & (d < 4.8)
    if np.mean(valid) < .12:
        return 'insufficient_depth'
    if np.mean(valid & (d < .8)) > .35:
        return 'near_occlusion'
    if last_stamp is not None and frame['depth_stamp']-last_stamp < .08:
        return 'cadence'
    return None


def recorded_frame(path):
    raw = Path(path).read_bytes()
    with np.load(path, allow_pickle=False) as data:
        now = max(float(data['rgb_stamp']), float(data['depth_stamp']))
    return read_snapshot(raw, now)  # Offline only; live callers use wall time.


def extrinsic(mount):
    result = np.eye(4)
    result[:3, :3] = quaternion_matrix(mount.quaternion)
    result[:3, 3] = mount.translation
    return result


def angle(rotation):
    return float(np.linalg.norm(cv2.Rodrigues(rotation)[0]))


def feature_depths(depth, pixels):
    """Same 3x3 median/valid-count/spread rule, evaluated in one NumPy batch."""
    pixels = np.rint(np.asarray(pixels)).astype(int)
    result = np.full(len(pixels), np.nan)
    if not len(pixels):
        return result
    dx, dy = np.meshgrid(np.arange(-1, 2), np.arange(-1, 2))
    xx, yy = pixels[:, 0, None]+dx.ravel(), pixels[:, 1, None]+dy.ravel()
    inside = (xx >= 0) & (xx < depth.shape[1]) & (yy >= 0) & (yy < depth.shape[0])
    patches = depth[np.clip(yy, 0, depth.shape[0]-1), np.clip(xx, 0, depth.shape[1]-1)]
    valid = inside & np.isfinite(patches) & (patches > .2) & (patches < 4.8)
    counts = valid.sum(axis=1)
    rows = np.flatnonzero(counts >= 5)
    ordered = np.sort(np.where(valid[rows], patches[rows], np.inf), axis=1)
    n = counts[rows]; idx = np.arange(len(rows))
    keep = ordered[idx, n-1]-ordered[:, 0] < .08
    median = (ordered[idx, (n-1)//2]+ordered[idx, n//2])/2
    result[rows[keep]] = median[keep]
    return result


class Features:
    def __init__(self, frame):
        self.frame = frame
        self.k = np.asarray(frame['intrinsic'], float).reshape(3, 3)
        self.distortion = np.asarray(frame['distortion'], float)
        gray = cv2.cvtColor(frame['rgb'], cv2.COLOR_RGB2GRAY)
        orb = cv2.ORB_create(nfeatures=3000, fastThreshold=10)
        keypoints, descriptors = orb.detectAndCompute(gray, None)
        if descriptors is None:
            raise InsufficientView('RGB-D image has no usable texture')
        uv = np.array([p.pt for p in keypoints], float)
        depths = feature_depths(frame['depth'], uv)
        keep = np.isfinite(depths)
        self.uv, self.descriptors = uv[keep], descriptors[keep]
        if len(self.uv) < 60:
            raise InsufficientView('Insufficient textured points with reliable depth')
        rays = cv2.undistortPoints(self.uv[:, None], self.k, self.distortion).reshape(-1, 2)
        self.points = np.column_stack((rays*depths[keep, None], depths[keep]))


def solve_pose(points, pixels, k, distortion):
    cv2.setRNGSeed(7)
    ok, r, t, indices = cv2.solvePnPRansac(points, pixels, k, distortion,
        iterationsCount=150, reprojectionError=2.5, confidence=.999, flags=cv2.SOLVEPNP_EPNP)
    if not ok or indices is None or len(indices) < 40 or len(indices)/len(points) < .6:
        raise InsufficientView('Insufficient PnP inliers')
    indices = indices[:, 0]
    ok, r, t = cv2.solvePnP(points[indices], pixels[indices], k, distortion,
        r, t, True, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(np.r_[r.ravel(), t.ravel()]).all():
        raise RgbdRejected('PnP refinement failed')
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = cv2.Rodrigues(r)[0], t[:, 0]
    return pose, indices


def register_features(reference, current):
    """Return reference optical <- current optical, never a CAN-initialized fit."""
    if (not np.allclose(reference.k, current.k, atol=1e-6)
            or not np.allclose(reference.distortion, current.distortion, atol=1e-8)):
        raise RgbdRejected('RGB-D intrinsics changed')
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
    pairs = matcher.knnMatch(reference.descriptors, current.descriptors, k=2)
    forward_candidates = [a for pair in pairs if len(pair) == 2 for a,b in [pair]
                          if a.distance < .75*b.distance and a.distance < 65]
    if len(forward_candidates) < 40:
        raise InsufficientView('Insufficient mutual RGB-D matches')
    # Only candidates that passed the forward ratio gate need a reverse
    # search. Keep the entire reference set and the same mutual match rule.
    ids = np.unique([a.trainIdx for a in forward_candidates])
    reverse = {ids[m.queryIdx]: m.trainIdx for m in matcher.match(
        current.descriptors[ids], reference.descriptors)}
    good = [a for a in forward_candidates if reverse.get(a.trainIdx) == a.queryIdx]
    if len(good) < 40:
        raise InsufficientView('Insufficient mutual RGB-D matches')
    ir, ic = np.array([(m.queryIdx, m.trainIdx) for m in good]).T
    forward, indices = solve_pose(reference.points[ir], current.uv[ic], current.k, current.distortion)
    backward, _ = solve_pose(current.points[ic], reference.uv[ir], reference.k, reference.distortion)
    delta = np.linalg.inv(forward)
    closure = forward@backward
    error = np.linalg.norm(current.points[ic][indices]@delta[:3, :3].T+delta[:3, 3]
                           - reference.points[ir][indices], axis=1)
    depth_median, depth_p90 = np.quantile(error, [.5, .9])
    spread = np.ptp(current.uv[ic][indices], axis=0)
    closure_m, closure_angle = np.linalg.norm(closure[:3, 3]), angle(closure[:3, :3])
    if (closure_m > .015 or closure_angle > math.radians(.6)
            or depth_median > .05 or depth_p90 > .15
            or np.linalg.norm(delta[:3, 3]) > .5 or angle(delta[:3, :3]) > math.radians(35)):
        raise RgbdRejected('RGB-D spatial/depth/bidirectional consistency failed')
    if spread[0] < 100 or spread[1] < 70:
        raise InsufficientView('RGB-D inlier coverage too narrow')
    quality = dict(matches=len(good), inliers=len(indices), depth_median_m=float(depth_median),
        depth_p90_m=float(depth_p90), closure_m=float(closure_m), closure_deg=math.degrees(closure_angle),
        pixel_spread=spread.tolist())
    return delta, quality


class RgbdOdometry:
    def __init__(self, mount, *, select_frames=False):
        self.ex = extrinsic(mount)
        self.key = self.last = None
        self.key_world = np.eye(4)
        self.world_camera = self.ex.copy()
        self.key_age = self.sequence = 0
        self.yaw = 0.
        self.failed = False
        self.select_frames = select_frames
        self.skip_reason = None
        self.last_input = None
        self.wait_start = None

    def update(self, frame, now_wall, now_mono):
        if self.failed:
            raise RgbdRejected('RGB-D localization failure is latched')
        try:
            self.skip_reason = None
            try:
                result = self._update(frame, now_wall, now_mono)
            except InsufficientView as exc:
                if not self.select_frames:
                    raise
                if self.wait_start is None:
                    self.wait_start = frame['depth_stamp']
                if (frame['depth_stamp']-self.wait_start > .30 or
                        (self.last is not None and frame['depth_stamp']-self.last['depth_stamp'] > .35)):
                    raise RgbdRejected('RGB-D selection timed out: '+str(exc)) from exc
                self.skip_reason = str(exc)
                return None
            if result is not None:
                self.wait_start = None
            return result
        except Exception:
            self.failed = True
            raise

    def _update(self, frame, now_wall, now_mono):
        stamp = frame['depth_stamp']
        if not 0 <= now_wall-stamp <= (ADAPTIVE_VISUAL_AGE_MS/1000 if self.select_frames else .35):
            raise RgbdRejected('RGB-D exposure expired')
        if self.select_frames:
            if self.last_input is not None:
                session, number, previous = self.last_input
                if (session != frame['session_id'] or frame['frame_number'] <= number
                        or not 0 < stamp-previous <= .5):
                    raise RgbdRejected('RGB-D session/frame/timestamp discontinuity')
            self.last_input = frame['session_id'], frame['frame_number'], stamp
            if self.wait_start is not None and (stamp-self.wait_start > .30 or
                    (self.last is not None and stamp-self.last['depth_stamp'] > .35)):
                raise RgbdRejected('RGB-D selection timed out')
            reason = image_selection(frame, self.last['depth_stamp'] if self.last is not None else None)
            if reason == 'cadence':
                self.skip_reason = reason
                return None
            if reason:
                raise InsufficientView(reason)
        if self.last is not None:
            if (frame['session_id'] != self.last['session_id']
                    or frame['frame_number'] <= self.last['frame_number']
                    or not 0 < stamp-self.last['depth_stamp'] <= .5):
                raise RgbdRejected('RGB-D session/frame/timestamp discontinuity')
        features = Features(frame)
        quality = None
        if self.key is None:
            self.key, self.key_world = features, self.ex.copy()
        else:
            delta, quality = register_features(self.key, features)
            world = self.key_world@delta
            step = np.linalg.inv(self.world_camera)@world
            dt = stamp-self.last['depth_stamp']
            if np.linalg.norm(step[:3, 3]) > .15*dt+.02 or angle(step[:3, :3]) > .4*dt+math.radians(1):
                raise RgbdRejected('RGB-D motion jump')
            self.world_camera = world
            self.key_age += 1
            if np.linalg.norm(delta[:3, 3]) > .04 or angle(delta[:3, :3]) > math.radians(3) or self.key_age >= 10:
                self.key, self.key_world, self.key_age = features, world.copy(), 0
        body = self.world_camera@np.linalg.inv(self.ex)
        tilt = math.acos(np.clip(body[2, 2], -1., 1.))
        if abs(body[2, 3]) > .06 or tilt > math.radians(5):
            raise RgbdRejected('Camera/body mounting or planar-motion consistency failed')
        wrapped = math.atan2(body[1, 0], body[0, 0])
        self.yaw += math.atan2(math.sin(wrapped-self.yaw), math.cos(wrapped-self.yaw))
        self.sequence += 1
        self.last = frame
        return dict(source='rgbd', state='tracking', coordinate_frame='world', child_frame='base_link',
            matched=quality is not None, sequence=self.sequence, session_id=frame['session_id'],
            frame_number=frame['frame_number'], xy_m=body[:2, 3].tolist(), yaw_rad=self.yaw,
            receive_monotonic_s=now_mono, receive_wall_s=now_wall,
            exposure_monotonic_s=now_mono-(now_wall-stamp), exposure_wall_s=stamp, stamp_ns=int(stamp*1e9),
            camera_world=self.world_camera.tolist(), quality=quality,
            drive_axle_offset_m=[.13, 0.],  # Manual drawing estimate, not wheel odometry.
            mount_estimated=True, navigation_ready=False, time_uncertainty_s=.04)
