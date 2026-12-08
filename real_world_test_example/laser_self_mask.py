"""Explicit installation-specific support returns, never a free-space mask."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np


class LaserSelfMask:
    def __init__(self, path, mount):
        data = json.loads(Path(path).read_text())
        mount_hash = hashlib.sha256(json.dumps(mount, sort_keys=True).encode()).hexdigest()
        if (data.get('user_confirmed_supports') is not True
                or data.get('laser_mount_sha256') != mount_hash
                or not data.get('source_scan_sha256') or not data.get('source')):
            raise ValueError('Self mask requires confirmed supports and matching installation')
        self.windows = data.get('beam_windows_mm', [])
        rear_radius = data.get('rear_support_radius_mm', 0)
        if type(rear_radius) is not int or rear_radius not in (0, 400):
            raise ValueError('Rear support radius must be disabled or explicitly 400 mm')
        self.rear_radius_mm = rear_radius
        self.base_angles = (np.arange(682)-340)*2*math.pi/1024+mount['yaw_rad']
        bands = data.get('beam_bands_mm')
        if bands is not None:
            if (data.get('support_region_mode') != 'bounded_side_bands' or self.windows
                    or not isinstance(bands, list) or not 1 <= len(bands) <= 4):
                raise ValueError('Side bands need an explicit installation profile')
            self.windows = []
            for first, last, low, high in bands:
                if (any(type(v) is not int for v in (first,last,low,high))
                        or not 0 <= first <= last < 682):
                    raise ValueError('Invalid side-support beam band')
                self.windows.extend([index, low, high] for index in range(first,last+1))
        max_range = data.get('max_support_range_mm', 200)
        if type(max_range) is not int or max_range not in (200, 300):
            raise ValueError('Unsupported side-support envelope')
        self.half_width_m = .208
        self.left_extent_m = self.right_extent_m = .208
        if not isinstance(self.windows, list) or not 1 <= len(self.windows) <= 160:
            raise ValueError('Invalid self-mask size')
        indices = set()
        for index, low, high in self.windows:
            angle = math.degrees((index-340)*2*math.pi/1024)
            if (any(type(v) is not int for v in (index, low, high)) or index in indices
                    or not 80 <= abs(angle) <= 115 or not 20 <= low < high <= max_range
                    or (bands is None and high-low > 70)):
                raise ValueError('Self mask may only exclude bounded side support returns')
            indices.add(index)
            # Every excluded endpoint must lie inside the declared physical
            # body/support envelope. Expand that envelope, never mask its padding.
            x = mount['translation_m'][0]+high/1000*math.cos(math.radians(angle)+mount['yaw_rad'])
            if bands is not None and abs(x) > .21375:
                raise ValueError('Side support lies beyond the body length')
            y = mount['translation_m'][1]+high/1000*math.sin(math.radians(angle)+mount['yaw_rad'])
            self.half_width_m = max(self.half_width_m, abs(y))
            self.left_extent_m = max(self.left_extent_m, y)
            self.right_extent_m = max(self.right_extent_m, -y)
        if rear_radius:
            rear = np.cos(self.base_angles) < 0
            x = mount['translation_m'][0]+rear_radius/1000*np.cos(self.base_angles[rear])
            if np.any(np.abs(x) > .21375):
                raise ValueError('Rear support region exceeds declared body length')
            y = mount['translation_m'][1]+rear_radius/1000*np.sin(self.base_angles[rear])
            self.left_extent_m = max(self.left_extent_m, float(np.max(y)))
            self.right_extent_m = max(self.right_extent_m, -float(np.min(y)))
            self.half_width_m = max(self.left_extent_m, self.right_extent_m)
        self.sha256 = hashlib.sha256(Path(path).read_bytes()).hexdigest()

    def excluded(self, ranges_mm):
        ranges = np.asarray(ranges_mm)
        if ranges.shape != (682,): raise ValueError('Self-mask scan geometry mismatch')
        result = np.zeros(682, bool)
        for index, low, high in self.windows:
            result[index] = low <= ranges[index] <= high
        if self.rear_radius_mm:
            result |= ((np.cos(self.base_angles) < 0) & (ranges >= 20)
                       & (ranges <= self.rear_radius_mm))
        # These rays are occluded, not clear: consumers must never raycast
        # excluded ranges as free or ignore a different return at this angle.
        return result
