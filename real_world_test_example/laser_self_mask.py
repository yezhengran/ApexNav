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
        if not isinstance(self.windows, list) or not 1 <= len(self.windows) <= 160:
            raise ValueError('Invalid self-mask size')
        indices = set()
        for index, low, high in self.windows:
            angle = math.degrees((index-340)*2*math.pi/1024)
            if (any(type(v) is not int for v in (index, low, high)) or index in indices
                    or not 80 <= abs(angle) <= 115 or not 20 <= low < high <= 200
                    or high-low > 70):
                raise ValueError('Self mask may only exclude bounded side support returns')
            indices.add(index)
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
