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


# Leave time for the second exposure and publication within the existing
# two-second stale-pose limit. Never extend a recovery by skipping frames.
MAX_REMATCH_GAP_S = 1.5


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


def consistent_flow(uv, other, focal):
    """Screen aliases on a short, slow-motion baseline, before either PnP fit.

    Each populated cell votes once. A patch of repetitive corners can have
    many more votes than the rest of the room if matches are pooled directly.
    The vote rejects outliers only. It never supplies a pose or translation.
    """
    flow = other - uv
    cell_size = max(1., focal / 7.5)
    cells = np.floor(uv / cell_size).astype(int)
    _, labels, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    labels = labels.ravel()
    voters = np.flatnonzero(counts >= 4)
    if len(voters) < 6:
        # Sparse views do not justify changing the original PnP denominator.
        return np.ones(len(flow), dtype=bool)
    votes = np.array([np.median(flow[labels == i], axis=0) for i in voters])
    motion = np.median(votes, axis=0)
    radius = max(.015 * focal, .4 * np.linalg.norm(motion))
    keep = np.linalg.norm(flow - motion, axis=1) <= radius
    if keep.mean() > .85:
        return np.ones(len(flow), dtype=bool)  # Leave ordinary parallax to RANSAC.
    if (keep.sum() < 40 or keep.mean() < .4 or
            np.count_nonzero(np.linalg.norm(votes - motion, axis=1) <= radius) <= len(votes)/2):
        raise InsufficientView('Ambiguous RGB-D motion across image cells')
    return keep


def register_features(reference, current, *, filter_repeats=False):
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
    if filter_repeats:
        focal = float(reference.k[0, 0])
        keep = consistent_flow(reference.uv[ir], current.uv[ic], focal)
        ir, ic = ir[keep], ic[keep]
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
    if len(ir) < len(good):
        for support in (reference.uv[ir][indices], current.uv[ic][indices]):
            cells = np.floor(support / max(1., focal / 7.5))
            _, counts = np.unique(cells, axis=0, return_counts=True)
            if np.count_nonzero(counts >= 3) < 6 or counts.max() > .5*len(indices):
                raise InsufficientView('Filtered inliers lack independent image support')
    quality = dict(matches=len(ir), inliers=len(indices), depth_median_m=float(depth_median),
        depth_p90_m=float(depth_p90), closure_m=float(closure_m), closure_deg=math.degrees(closure_angle),
        pixel_spread=spread.tolist())
    if filter_repeats:
        quality.update(raw_matches=len(good), filtered_matches=len(good)-len(ir))
    return delta, quality


class RgbdOdometry:
    def __init__(self, mount, *, select_frames=False, robust_visual=False, recover_gaps=False,
                 planar_odometry=False):
        if robust_visual and not select_frames:
            raise ValueError('Robust visual tracking requires adaptive frame selection')
        if recover_gaps and not robust_visual:
            raise ValueError('Frame gap recovery requires robust visual tracking')
        self.recover_gaps = recover_gaps
        self.rematching = False
        self.robust_visual = robust_visual
        self.previous_features = None
        self.ex = extrinsic(mount)
        self.inv_ex = np.linalg.inv(self.ex)
        self.planar_odometry = planar_odometry
        self.planar_body = np.eye(4)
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

    def _integrate_planar(self, step):
        # Registration and jump rejection stay in optical SE(3). Remove the
        # camera lever arm before integrating the local base increment in SE(2).
        delta = self.ex @ step @ self.inv_ex
        self.planar_body[:2, 3] += self.planar_body[:2, :2] @ delta[:2, 3]
        heading = self.yaw + math.atan2(delta[1, 0], delta[0, 0])
        c, s = math.cos(heading), math.sin(heading)
        self.planar_body[:2, :2] = ((c, -s), (s, c))

    def _match(self, features, stamp):
        if self.rematching:
            # Re-anchor to the last accepted exposure in the original world.
            # A failed attempt never becomes a reference for the next one.
            delta, quality = register_features(self.previous_features, features, filter_repeats=True)
            quality.update(reference_frame=self.last['frame_number'],
                           gap_s=stamp-self.last['depth_stamp'], adaptive_promotion=True)
            return self.world_camera @ delta, delta, quality, True
        if not self.robust_visual:
            delta, quality = register_features(self.key, features)
            return self.key_world @ delta, delta, quality, False

        reference, origin = self.key, self.key_world
        retry = None
        try:
            delta, quality = register_features(reference, features, filter_repeats=True)
        except InsufficientView as exc:
            # Only low support is retryable. The previous exposure must already
            # have a verified transform in this session. Never chain skipped frames.
            if (self.previous_features is self.key or self.previous_features is None
                    or stamp - self.last['depth_stamp'] > .35):
                raise
            retry = str(exc)
            reference, origin = self.previous_features, self.world_camera
            delta, quality = register_features(reference, features, filter_repeats=True)
        # Shorten the baseline in difficult views, keeping the normal key in
        # stable views to avoid integrating frame-to-frame drift unnecessarily.
        weak = (quality['inliers'] < .7*quality['raw_matches'] or
                quality['filtered_matches'] >= .2*quality['raw_matches'])
        promote = retry is not None or (weak and self.key_age >= 1)
        quality.update(reference_frame=reference.frame['frame_number'], retry_reason=retry,
                       adaptive_promotion=promote)
        return origin @ delta, delta, quality, promote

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
                if self._selection_expired(frame['depth_stamp']):
                    raise RgbdRejected('RGB-D selection timed out: '+str(exc)) from exc
                self.skip_reason = str(exc)
                return None
            if result is not None:
                self.wait_start = None
                self.rematching = False
            return result
        except Exception:
            self.failed = True
            raise

    def _selection_expired(self, stamp):
        limit = MAX_REMATCH_GAP_S if self.rematching else .35
        return (stamp-self.wait_start > .30 or
                (self.last is not None and stamp-self.last['depth_stamp'] > limit))

    def _update(self, frame, now_wall, now_mono):
        stamp = frame['depth_stamp']
        if not 0 <= now_wall-stamp <= (ADAPTIVE_VISUAL_AGE_MS/1000 if self.select_frames else .35):
            raise RgbdRejected('RGB-D exposure expired')
        if self.select_frames:
            if self.last_input is not None:
                session, number, previous = self.last_input
                if session != frame['session_id'] or frame['frame_number'] <= number or stamp <= previous:
                    raise RgbdRejected('RGB-D session/frame/timestamp discontinuity')
                # A cadence-only skip is not a usable reference. Check the
                # last accepted pose as well as the previous input.
                if not self.rematching and (stamp-previous > .5 or
                        (self.last is not None and stamp-self.last['depth_stamp'] > .5)):
                    if not (self.recover_gaps and self.sequence >= 2 and self.wait_start is None
                            and stamp-self.last['depth_stamp'] <= MAX_REMATCH_GAP_S):
                        raise RgbdRejected('RGB-D session/frame/timestamp discontinuity')
                    self.rematching = True
            self.last_input = frame['session_id'], frame['frame_number'], stamp
            if self.wait_start is not None and self._selection_expired(stamp):
                raise RgbdRejected('RGB-D selection timed out')
            reason = image_selection(frame, self.last['depth_stamp'] if self.last is not None else None)
            if reason == 'cadence':
                self.skip_reason = reason
                return None
            if reason:
                raise InsufficientView(reason)
        if self.last is not None:
            limit = MAX_REMATCH_GAP_S if self.rematching else .5
            if (frame['session_id'] != self.last['session_id']
                    or frame['frame_number'] <= self.last['frame_number']
                    or not 0 < stamp-self.last['depth_stamp'] <= limit):
                raise RgbdRejected('RGB-D session/frame/timestamp discontinuity')
        features = Features(frame)
        quality = None
        if self.key is None:
            self.key, self.key_world = features, self.ex.copy()
        else:
            world, delta, quality, promote = self._match(features, stamp)
            step = np.linalg.inv(self.world_camera)@world
            # The controller has already braked. A longer gap must not
            # enlarge the displacement or rotation accepted by this gate.
            dt = min(.5, stamp-self.last['depth_stamp'])
            if (not np.isfinite(step).all() or np.linalg.norm(step[:3, 3]) > .15*dt+.02 or
                    angle(step[:3, :3]) > .4*dt+math.radians(1)):
                raise RgbdRejected('RGB-D motion jump')
            if self.planar_odometry:
                self._integrate_planar(step)
            self.world_camera = world
            self.key_age += 1
            if (promote or np.linalg.norm(delta[:3, 3]) > .04
                    or angle(delta[:3, :3]) > math.radians(3) or self.key_age >= 10):
                self.key, self.key_world, self.key_age = features, world.copy(), 0
        if self.planar_odometry:
            body = self.planar_body
            camera = body @ self.ex
        else:
            camera = self.world_camera
            body = camera @ self.inv_ex
            tilt = math.acos(np.clip(body[2, 2], -1., 1.))
            if abs(body[2, 3]) > .06 or tilt > math.radians(5):
                raise RgbdRejected('Camera/body mounting or planar-motion consistency failed')
        wrapped = math.atan2(body[1, 0], body[0, 0])
        self.yaw += math.atan2(math.sin(wrapped-self.yaw), math.cos(wrapped-self.yaw))
        self.sequence += 1
        self.last = frame
        if self.robust_visual:
            self.previous_features = features
        return dict(source='rgbd', state='tracking', coordinate_frame='world', child_frame='base_link',
            matched=quality is not None, sequence=self.sequence, session_id=frame['session_id'],
            frame_number=frame['frame_number'], xy_m=body[:2, 3].tolist(), yaw_rad=self.yaw,
            receive_monotonic_s=now_mono, receive_wall_s=now_wall,
            exposure_monotonic_s=now_mono-(now_wall-stamp), exposure_wall_s=stamp, stamp_ns=int(stamp*1e9),
            camera_world=camera.tolist(), quality=quality, planar_odometry=self.planar_odometry,
            drive_axle_offset_m=[.13, 0.],  # Manual drawing estimate, not wheel odometry.
            mount_estimated=True, navigation_ready=False, time_uncertainty_s=.04)
