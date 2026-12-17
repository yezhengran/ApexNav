"""Offline 2-D laser registration; no hardware, ROS, CAN or motion fallback.

Current scan -> previous scan estimates x, y AND yaw. Results stay in laser
coordinates. Converting to base_link needs measured extrinsics (including the
lever arm); receipt timestamps are not calibrated scan timestamps.
"""
from dataclasses import dataclass
import math

import numpy as np


class LocalizationRejected(ValueError):
    """No usable pose; callers must not substitute identity or CAN as success."""


class InsufficientSurfaces(LocalizationRejected):
    """Not enough real patches for a fit, before any transform is estimated."""


class InsufficientOverlap(LocalizationRejected):
    """Too few correspondences to return a transform."""


class NumericalConvergenceRejected(LocalizationRejected):
    """Iteration cap only; geometric failures must never enter a retry path."""


class BidirectionalConsistencyRejected(LocalizationRejected):
    """Both fits completed but disagree; retain measurements for diagnostics."""
    def __init__(self, translation, angle, policy):
        self.diagnostics = dict(translation_m=translation, angle_deg=math.degrees(angle),
            translation_limit_m=policy.closure_translation_m, angle_limit_deg=policy.closure_angle_deg)
        super().__init__('Bidirectional registration inconsistent: '
            f'{translation:.6f} m / {math.degrees(angle):.6f} deg')


@dataclass(frozen=True)
class Cloud:
    points: np.ndarray
    normals: np.ndarray


@dataclass(frozen=True)
class RegistrationPolicy:
    min_samples: int = 40
    sparse_surface_support: bool = False
    correspondence_m: float = .10
    overlap: float = .55
    condition_ratio: float = .002
    median_residual_m: float = .02
    tail_residual_m: float = .04
    tail_quantile: float = .9
    iterations: int = 30
    translation_tolerance_m: float = .0001
    angle_tolerance_rad: float = .0001
    fallback_translation_m: float = .001
    fallback_angle_rad: float = .0005
    closure_translation_m: float = .015
    closure_angle_deg: float = .5


POLICIES = {
    'strict': RegistrationPolicy(),
    # Narrow-FOV experiment: tolerate fewer surfaces and up to 20% outliers.
    # Still require full-rank geometry, a reverse fit and bounded motion.
    'front150_relaxed': RegistrationPolicy(min_samples=24, correspondence_m=.15,
        overlap=.35, condition_ratio=.0005, median_residual_m=.035, tail_residual_m=.08,
        tail_quantile=.8, iterations=50, translation_tolerance_m=.001, angle_tolerance_rad=.0005,
        fallback_translation_m=.003, fallback_angle_rad=.0015,
        closure_translation_m=.025, closure_angle_deg=1.),
    # User-selected navigation precision. Keep observable geometry and two-way
    # consistency, but tolerate sparser overlap and centimetre-scale residuals.
    'front150_navigation': RegistrationPolicy(min_samples=24, sparse_surface_support=True, correspondence_m=.18,
        overlap=.25, condition_ratio=.0001, median_residual_m=.05, tail_residual_m=.10,
        tail_quantile=.8, iterations=50, translation_tolerance_m=.001, angle_tolerance_rad=.0005,
        fallback_translation_m=.003, fallback_angle_rad=.0015,
        closure_translation_m=.04, closure_angle_deg=2.),
}


def _surface_patches(points, valid, radius, max_gap, max_ratio):
    width = 2*radius+1
    windows = np.arange(radius, len(points)-radius)[:, None]+np.arange(-radius, radius+1)
    patches = points[windows]
    centered = patches-patches.mean(axis=1, keepdims=True)
    covariance = np.einsum('nki,nkj->nij', centered, centered)/width
    values, vectors = np.linalg.eigh(covariance)
    good = (valid[windows].all(axis=1)
            & (np.linalg.norm(np.diff(patches, axis=1), axis=2).max(axis=1) < max_gap)
            & (values[:, 1] > .000025)
            & (values[:, 0] < max_ratio*values[:, 1]))
    return windows[good, radius], vectors[good, :, 0]


def scan_cloud(ranges_mm, angle_min, angle_increment, *, beam_mask=None, min_samples=40,
               sparse_surface_support=False, stats=None, sparse_start=False):
    """Local surface samples for tracking, NOT an obstacle/free-space filter.

    Track 0.30..4.095 m; invalid/near/far beams remain unknown to this module.
    Contiguous windows cannot cross a missing return or depth edge.
    Raw scans must remain available to the separate collision/map consumer.
    """
    raw = np.asarray(ranges_mm)
    if (raw.ndim != 1 or not 5 <= len(raw) <= 1200 or raw.dtype.kind not in 'iu'
            or np.any(raw < 0) or np.any(raw > 262143)
            or not math.isfinite(angle_min) or not 0 < angle_increment < .02):
        raise LocalizationRejected('Invalid scan geometry or ranges')
    distance = raw.astype(float)/1000
    angle = angle_min + np.arange(len(raw))*angle_increment
    points = distance[:, None]*np.column_stack((np.cos(angle), np.sin(angle)))
    valid = (distance >= .30) & (distance <= 4.095)
    if beam_mask is not None:
        mask = np.asarray(beam_mask)
        if mask.shape != valid.shape or mask.dtype.kind != 'b':
            raise LocalizationRejected('Invalid localization beam mask')
        valid &= mask
    indices, normals = _surface_patches(points, valid, 2, .12, .04)
    centers = len(indices)
    # A sparse first view can still supply enough distinct short patches.
    # Only the reference seed uses the smaller long-window count. Keep the
    # normal diversity, total sample count and both fit directions unchanged.
    anchor_min = 8 if sparse_start and min_samples == 24 else min_samples//2
    if sparse_surface_support and anchor_min <= centers < 2*min_samples:
        # Quantization noise on a single wall can make short-window normals
        # appear diverse. Require independent directions in the longer fits.
        spectrum = np.linalg.eigvalsh(normals.T@normals)
        if spectrum[0] < .01*spectrum[1]:
            raise LocalizationRejected('Degenerate sparse view: nearly parallel surface normals')
        # Only supplement short, contiguous surfaces in sparse views. Require
        # tighter gaps and straighter patches, keeping the five-beam normal
        # wherever available. Each real beam contributes at most one point.
        short, short_normals = _surface_patches(points, valid, 1, .08, .02)
        extra = ~np.isin(short, indices)
        indices = np.concatenate((indices, short[extra]))
        normals = np.vstack((normals, short_normals[extra]))
    if stats is not None:
        stats.update(five_beam=centers, three_beam=len(indices)-centers)
    cloud = Cloud(points[indices], normals)
    if len(indices) < min_samples:
        raise InsufficientSurfaces(f'Insufficient or invalid surface samples: {len(indices)}/{min_samples} '
                                   f'({centers} centers)')
    _validate_cloud(cloud, min_samples)
    return cloud


def _validate_cloud(cloud, min_samples=40):
    p, n = np.asarray(cloud.points), np.asarray(cloud.normals)
    if (p.ndim != 2 or p.shape[1] != 2 or n.shape != p.shape
            or min_samples not in (24,40) or not min_samples <= len(p) <= 1200 or not np.isfinite(p).all()
            or not np.isfinite(n).all() or np.any(np.linalg.norm(p, axis=1) > 10)
            or not np.allclose(np.linalg.norm(n, axis=1), 1, atol=1e-5)):
        raise LocalizationRejected('Insufficient or invalid surface samples')


def transform(x=0., y=0., yaw=0.):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0., 0., 1.]])


def _validate_transform(t):
    if (t.shape != (3, 3) or not np.isfinite(t).all()
            or not np.allclose(t[2], [0, 0, 1], atol=1e-8)
            or not np.allclose(t[:2, :2].T@t[:2, :2], np.eye(2), atol=1e-8)
            or not math.isclose(np.linalg.det(t[:2, :2]), 1, abs_tol=1e-8)):
        raise LocalizationRejected('Initial guess must be a rigid SE(2) transform')


def _matches(source, target, pose, policy=POLICIES['strict']):
    q = source.points@pose[:2, :2].T+pose[:2, 2]
    # Bounded NumPy implementation avoids another runtime dependency. At most
    # 1200 samples per scan; no unbounded point-cloud allocation.
    distances = ((q[:, None, :]-target.points[None, :, :])**2).sum(axis=2)
    index = distances.argmin(axis=1)
    good = distances[np.arange(len(q)), index] < policy.correspondence_m**2
    q, index = q[good], index[good]
    n = target.normals[index]
    residual = np.sum((q-target.points[index])*n, axis=1)
    jacobian = np.column_stack((n, -n[:, 0]*q[:, 1]+n[:, 1]*q[:, 0]))
    if len(q) < policy.min_samples or len(q)/len(source.points) < policy.overlap:
        raise InsufficientOverlap('Insufficient scan overlap')
    return residual, jacobian, q


def _condition(jacobian, q, policy=POLICIES['strict']):
    # Scale angular displacement by scene radius before assessing observability.
    scale = max(.3, float(np.median(np.linalg.norm(q, axis=1))))
    normalized = jacobian/np.array([1., 1., scale])
    eigenvalues = np.linalg.eigvalsh(normalized.T@normalized)
    if eigenvalues[0] <= 0 or eigenvalues[0]/eigenvalues[-1] < policy.condition_ratio:
        raise LocalizationRejected('Degenerate geometry: x/y/yaw not observable')
    return float(eigenvalues[-1]/eigenvalues[0])


def _small_cycle(history):
    """Recognize a repeated sub-mm cycle of 2..4 states, not stagnation.

    Nearest-point surface normals can switch at a Voronoi boundary even when
    the range data have only millimetre resolution. Require BOTH
    consecutive periods to repeat within 0.1 micrometre / 1e-7 rad, and cap
    EVERY pair of states, not just adjacent updates, at 0.5mm / 0.0002rad.
    Larger cycles, slow drift and exhausted iterations still fail. This is a
    numerical termination rule; all physical quality checks remain mandatory.
    """
    def difference(a, b):
        d = a@np.linalg.inv(b)
        return float(np.linalg.norm(d[:2, 2])), abs(math.atan2(d[1, 0], d[0, 0]))
    for period in range(2, 5):
        if len(history) < 2*period:
            continue
        old, recent = history[-2*period:-period], history[-period:]
        if any(x > 1e-7 or y > 1e-7 for x, y in
               (difference(a[0], b[0]) for a, b in zip(old, recent))):
            continue
        spans = [difference(a[0], b[0]) for i, a in enumerate(recent) for b in recent[i+1:]]
        distance, angle = max(d[0] for d in spans), max(d[1] for d in spans)
        if distance > .0005 or angle > .0002:
            continue
        # Each candidate was evaluated with its own correspondences. Return
        # the lowest robust mean cost and recheck full geometric quality.
        chosen = min(recent, key=lambda entry: entry[1])
        return chosen[0].copy(), dict(cycle_period=period,
            cycle_translation_m=distance, cycle_yaw_rad=angle)
    return None


def _fit(source, target, initial, *, resolve_small_cycles=False, resolution_tolerance=False,
         policy=POLICIES['strict']):
    pose = initial.copy()
    history, termination = [], dict(convergence='small_update')
    translation_tolerance, angle_tolerance = ((policy.fallback_translation_m, policy.fallback_angle_rad)
        if resolution_tolerance else (policy.translation_tolerance_m, policy.angle_tolerance_rad))
    for iteration in range(policy.iterations):
        residual, jacobian, q = _matches(source, target, pose, policy)
        _condition(jacobian, q, policy)
        if resolve_small_cycles:
            absolute = np.abs(residual)
            cost = float(np.mean(np.where(absolute <= .015, .5*residual**2, .015*(absolute-.0075))))
            history = (history+[(pose.copy(), cost)])[-8:]
            cycle = _small_cycle(history)
            if cycle is not None:
                pose, details = cycle
                termination = dict(convergence='bounded_cycle', **details)
                break
        weights = np.sqrt(np.minimum(1., .015/np.maximum(np.abs(residual), 1e-9)))
        delta = np.linalg.lstsq(jacobian*weights[:, None], -residual*weights, rcond=None)[0]
        if np.linalg.norm(delta[:2]) > .08 or abs(delta[2]) > .10:
            raise LocalizationRejected('Registration update too large')
        pose = transform(*delta)@pose
        # Numerical tolerance, not a claimed pose accuracy: ranges are stored
        # in millimetres. A 0.1mm / 0.0001rad update is already sub-resolution;
        # demanding 20 micrometres caused nearest-neighbour limit cycles.
        if np.linalg.norm(delta[:2]) < translation_tolerance and abs(delta[2]) < angle_tolerance:
            break
    else:
        raise NumericalConvergenceRejected('Registration did not converge')
    residual, jacobian, q = _matches(source, target, pose, policy)
    condition = _condition(jacobian, q, policy)
    median, p90 = np.quantile(np.abs(residual), [.5, .9])
    tail = float(np.quantile(np.abs(residual), policy.tail_quantile))
    if median > policy.median_residual_m or tail > policy.tail_residual_m:
        raise LocalizationRejected('Surface residual too large')
    return pose, dict(inliers=len(q), overlap=len(q)/len(source.points),
                     median_residual_m=float(median), p90_residual_m=float(p90),
                     normalized_condition=condition, iterations=iteration+1,
                     tail_quantile=policy.tail_quantile, tail_residual_m=tail, **termination)


def _fit_with_fallback(source, target, initial, resolve_small_cycles, allow_resolution_fallback,
                       policy=POLICIES['strict']):
    try:
        return _fit(source, target, initial, resolve_small_cycles=resolve_small_cycles, policy=policy)
    except NumericalConvergenceRejected:
        if not allow_resolution_fallback:
            raise
    # One deterministic numerical retry from the SAME initial pose. No sensor
    # retry, CAN prior, identity substitution or relaxation of geometric gates.
    # The policy's solver stopping tolerances are NOT accuracy guarantees.
    pose, quality = _fit(source, target, initial, resolve_small_cycles=resolve_small_cycles,
                         resolution_tolerance=True, policy=policy)
    quality.update(numerical_fallback='range_resolution', strict_iterations=policy.iterations,
                   translation_tolerance_m=policy.fallback_translation_m, angle_tolerance_rad=policy.fallback_angle_rad)
    return pose, quality


def register_pair(current, previous, initial=None, *, resolve_small_cycles=False,
                  allow_resolution_fallback=False, quality_profile='strict'):
    """Return T_previous_current plus quality, or raise without a pose.

    Small adjacent-scan estimator only: <=0.12m and <=10 degrees. No global
    relocalization, deskew, loop closure, timestamp synchronization or base TF.
    Bidirectional checks and geometry gates are necessary, not proof of accuracy.
    """
    if quality_profile not in POLICIES: raise ValueError('Unknown registration quality profile')
    policy = POLICIES[quality_profile]
    _validate_cloud(current, policy.min_samples)
    _validate_cloud(previous, policy.min_samples)
    initial = np.eye(3) if initial is None else np.asarray(initial, dtype=float)
    _validate_transform(initial)
    limit_angle = math.radians(10)
    if np.linalg.norm(initial[:2, 2]) > .12 or abs(math.atan2(initial[1, 0], initial[0, 0])) > limit_angle:
        raise LocalizationRejected('Initial guess exceeds adjacent-scan limits')
    forward, quality = _fit_with_fallback(current, previous, initial, resolve_small_cycles,
                                         allow_resolution_fallback, policy)
    if np.linalg.norm(forward[:2, 2]) > .12 or abs(math.atan2(forward[1, 0], forward[0, 0])) > limit_angle:
        raise LocalizationRejected('Observed increment exceeds adjacent-scan limits')
    backward, reverse_quality = _fit_with_fallback(previous, current, np.linalg.inv(forward),
                                                   resolve_small_cycles, allow_resolution_fallback, policy)
    closure = forward@backward
    translation = float(np.linalg.norm(closure[:2, 2]))
    angle = abs(math.atan2(closure[1, 0], closure[0, 0]))
    if translation > policy.closure_translation_m or angle > math.radians(policy.closure_angle_deg):
        raise BidirectionalConsistencyRejected(translation, angle, policy)
    quality.update(reverse=reverse_quality, quality_profile=quality_profile, closure_translation_m=translation,
                   closure_yaw_deg=math.degrees(angle), coordinate_frame='laser_unaligned',
                   diagnostic_only=True, navigation_ready=False)
    return forward, quality
