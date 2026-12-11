"""One robot-relative laser selection for tracking, mapping and collision.

The sensor still acquires its native scan. Excluded rays mean unknown, never
infinite range or free space. Mount translation does not change ray bearing.
"""
import math
import numpy as np

PROFILES = ('full', 'front150')


def beam_mask(metadata, mount, profile='front150'):
    if profile not in PROFILES:
        raise ValueError('Unknown laser scan profile')
    count = metadata['count']
    start, step = metadata['angle_min_rad'], metadata['angle_increment_rad']
    if count != 682 or not math.isfinite(start) or not 0 < step < .02:
        raise ValueError('Invalid laser sector geometry')
    if profile == 'full':
        return np.ones(count, bool)
    if mount is None or mount.get('parent_frame') != 'base_link' or not math.isfinite(mount.get('yaw_rad', math.nan)):
        raise ValueError('Front sector requires laser yaw relative to base_link')
    angles = start+np.arange(count)*step+mount['yaw_rad']
    bearing = np.arctan2(np.sin(angles), np.cos(angles))
    selected = np.abs(bearing) <= math.radians(75)+1e-12
    # Reject an installation whose native blind sector cuts into the requested FOV.
    if selected.sum() < math.floor(math.radians(150)/step):
        raise ValueError('Native scan does not cover robot-forward +/-75 degrees; rotate the laser mount')
    return selected


def mapping_ranges(ranges_mm, metadata, mount, profile='front150'):
    raw = np.asarray(ranges_mm)
    if raw.shape != (682,) or raw.dtype.kind not in 'iu' or np.any(raw < 0) or np.any(raw > 262143):
        raise ValueError('Invalid laser ranges')
    ranges = raw.astype(float)/1000
    valid = beam_mask(metadata, mount, profile) & (ranges >= .02) & (ranges <= 5.6)
    return ranges, valid
