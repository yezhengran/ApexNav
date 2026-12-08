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


class NumericalConvergenceRejected(LocalizationRejected):
    """Iteration cap only; geometric failures must never enter a retry path."""


@dataclass(frozen=True)
class Cloud:
    points: np.ndarray
    normals: np.ndarray


def scan_cloud(ranges_mm, angle_min, angle_increment):
    """Local surface samples for tracking, NOT an obstacle/free-space filter.

    Track 0.30..4.095 m; invalid/near/far beams remain unknown to this module.
    Adjacent five-beam windows cannot cross a missing return or depth edge.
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
    offsets = np.arange(-2, 3)
    windows = np.arange(2, len(raw)-2)[:, None]+offsets
    patches = points[windows]
    centered = patches-patches.mean(axis=1, keepdims=True)
    covariance = np.einsum('nki,nkj->nij', centered, centered)/5
    values, vectors = np.linalg.eigh(covariance)
    good = (valid[windows].all(axis=1)
            & (np.linalg.norm(np.diff(patches, axis=1), axis=2).max(axis=1) < .12)
            & (values[:, 1] > .000025)
            & (values[:, 0] < .04*values[:, 1]))
    cloud = Cloud(points[2:-2][good], vectors[good, :, 0])
    _validate_cloud(cloud)
    return cloud


def _validate_cloud(cloud):
    p, n = np.asarray(cloud.points), np.asarray(cloud.normals)
    if (p.ndim != 2 or p.shape[1] != 2 or n.shape != p.shape
            or not 40 <= len(p) <= 1200 or not np.isfinite(p).all()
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


def _matches(source, target, pose):
    q = source.points@pose[:2, :2].T+pose[:2, 2]
    # Bounded NumPy implementation avoids another runtime dependency. At most
    # 1200 samples per scan; no unbounded point-cloud allocation.
    distances = ((q[:, None, :]-target.points[None, :, :])**2).sum(axis=2)
    index = distances.argmin(axis=1)
    good = distances[np.arange(len(q)), index] < .10**2
    q, index = q[good], index[good]
    n = target.normals[index]
    residual = np.sum((q-target.points[index])*n, axis=1)
    jacobian = np.column_stack((n, -n[:, 0]*q[:, 1]+n[:, 1]*q[:, 0]))
    if len(q) < 40 or len(q)/len(source.points) < .55:
        raise LocalizationRejected('Insufficient scan overlap')
    return residual, jacobian, q


def _condition(jacobian, q):
    # Scale angular displacement by scene radius before assessing observability.
    scale = max(.3, float(np.median(np.linalg.norm(q, axis=1))))
    normalized = jacobian/np.array([1., 1., scale])
    eigenvalues = np.linalg.eigvalsh(normalized.T@normalized)
    if eigenvalues[0] <= 0 or eigenvalues[0]/eigenvalues[-1] < .002:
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


def _fit(source, target, initial, *, resolve_small_cycles=False, resolution_tolerance=False):
    pose = initial.copy()
    history, termination = [], dict(convergence='small_update')
    translation_tolerance, angle_tolerance = (.001, .0005) if resolution_tolerance else (.0001, .0001)
    for iteration in range(30):
        residual, jacobian, q = _matches(source, target, pose)
        _condition(jacobian, q)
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
    residual, jacobian, q = _matches(source, target, pose)
    condition = _condition(jacobian, q)
    median, p90 = np.quantile(np.abs(residual), [.5, .9])
    if median > .02 or p90 > .04:
        raise LocalizationRejected('Surface residual too large')
    return pose, dict(inliers=len(q), overlap=len(q)/len(source.points),
                     median_residual_m=float(median), p90_residual_m=float(p90),
                     normalized_condition=condition, iterations=iteration+1, **termination)


def _fit_with_fallback(source, target, initial, resolve_small_cycles, allow_resolution_fallback):
    try:
        return _fit(source, target, initial, resolve_small_cycles=resolve_small_cycles)
    except NumericalConvergenceRejected:
        if not allow_resolution_fallback:
            raise
    # One deterministic numerical retry from the SAME initial pose. No sensor
    # retry, CAN prior, identity substitution or relaxation of geometric gates.
    # 1mm / 0.0005rad are solver stopping tolerances, NOT accuracy guarantees.
    pose, quality = _fit(source, target, initial, resolve_small_cycles=resolve_small_cycles,
                         resolution_tolerance=True)
    quality.update(numerical_fallback='range_resolution', strict_iterations=30,
                   translation_tolerance_m=.001, angle_tolerance_rad=.0005)
    return pose, quality


def register_pair(current, previous, initial=None, *, resolve_small_cycles=False,
                  allow_resolution_fallback=False):
    """Return T_previous_current plus quality, or raise without a pose.

    Small adjacent-scan estimator only: <=0.12m and <=10 degrees. No global
    relocalization, deskew, loop closure, timestamp synchronization or base TF.
    Bidirectional checks and geometry gates are necessary, not proof of accuracy.
    """
    _validate_cloud(current)
    _validate_cloud(previous)
    initial = np.eye(3) if initial is None else np.asarray(initial, dtype=float)
    _validate_transform(initial)
    limit_angle = math.radians(10)
    if np.linalg.norm(initial[:2, 2]) > .12 or abs(math.atan2(initial[1, 0], initial[0, 0])) > limit_angle:
        raise LocalizationRejected('Initial guess exceeds adjacent-scan limits')
    forward, quality = _fit_with_fallback(current, previous, initial, resolve_small_cycles,
                                         allow_resolution_fallback)
    if np.linalg.norm(forward[:2, 2]) > .12 or abs(math.atan2(forward[1, 0], forward[0, 0])) > limit_angle:
        raise LocalizationRejected('Observed increment exceeds adjacent-scan limits')
    backward, reverse_quality = _fit_with_fallback(previous, current, np.linalg.inv(forward),
                                                   resolve_small_cycles, allow_resolution_fallback)
    closure = forward@backward
    translation = float(np.linalg.norm(closure[:2, 2]))
    angle = abs(math.atan2(closure[1, 0], closure[0, 0]))
    if translation > .015 or angle > math.radians(.5):
        raise LocalizationRejected('Bidirectional registration inconsistent')
    quality.update(reverse=reverse_quality, closure_translation_m=translation,
                   closure_yaw_deg=math.degrees(angle), coordinate_frame='laser_unaligned',
                   diagnostic_only=True, navigation_ready=False)
    return forward, quality
