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
        self.windows = data['beam_windows_mm']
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
                    or high-low > 70):
                raise ValueError('Self mask may only exclude bounded side support returns')
            indices.add(index)
            y = mount['translation_m'][1]+high/1000*math.sin(math.radians(angle)+mount['yaw_rad'])
            self.half_width_m = max(self.half_width_m, abs(y))
            self.left_extent_m = max(self.left_extent_m, y)
            self.right_extent_m = max(self.right_extent_m, -y)
        self.sha256 = hashlib.sha256(Path(path).read_bytes()).hexdigest()

    def excluded(self, ranges_mm):
        ranges = np.asarray(ranges_mm)
        if ranges.shape != (682,): raise ValueError('Self-mask scan geometry mismatch')
        result = np.zeros(682, bool)
        for index, low, high in self.windows:
            result[index] = low <= ranges[index] <= high
        # These rays are occluded, not clear: consumers must never raycast
        # excluded ranges as free or ignore a different return at this angle.
        return result
