"""Replay a saved finite URG capture offline; never open hardware or publish TF."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

from . import laser_registration as registration
from .record_static_sensors import validate_laser


def replay(path, *, resolve_small_cycles=False):
    if not path.is_file() or path.stat().st_size > 1_000_000:
        raise ValueError('Expected a saved finite JSONL file, <=1MB')
    raw = path.read_bytes()
    rows = [json.loads(line) for line in raw.splitlines()]
    # Validate data relative to its archived time; this is explicitly NOT a
    # live freshness check and must never be reused as one.
    scans, _ = validate_laser(raw, rows[1]['receive_wall_s'], rows[-2]['receive_wall_s'])
    meta = rows[0]
    report = dict(mode='offline_replay', completed=False, diagnostic_only=True,
                  starts_motion=False, navigation_ready=False, time_is_synchronized=False,
                  coordinate_frame='laser_unaligned', can_prior_used=False,
                  resolve_small_cycles=resolve_small_cycles,
                  input_sha256=hashlib.sha256(raw).hexdigest(),
                  registration_sha256=hashlib.sha256(Path(registration.__file__).read_bytes()).hexdigest(),
                  replay_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  total_pairs=len(scans)-1, accepted_pairs=0, pairs=[], errors=[])
    previous, world = None, np.eye(3)
    runtimes = []
    for row in scans:
        started = time.perf_counter()
        try:
            current = registration.scan_cloud(row['ranges_mm'], meta['angle_min_rad'], meta['angle_increment_rad'])
            if previous is not None:
                delta, quality = registration.register_pair(current, previous,
                    resolve_small_cycles=resolve_small_cycles)
                world = world@delta
                report['pairs'].append(dict(index=row['index'], sensor_ms=row['sensor_ms'],
                    receive_wall_s=row['receive_wall_s'], xy_m=world[:2, 2].tolist(),
                    yaw_deg=math.degrees(math.atan2(world[1, 0], world[0, 0])), **quality))
            previous = current
        except registration.LocalizationRejected as exc:
            report['errors'].append(dict(index=row['index'], reason=str(exc)))
            break  # No silent identity, CAN fallback or restart after failure.
        finally:
            runtimes.append(time.perf_counter()-started)
    report['accepted_pairs'] = len(report['pairs'])
    report['completed'] = not report['errors'] and report['accepted_pairs'] == report['total_pairs']
    report.update(final_laser_xy_m=world[:2, 2].tolist(),
                  final_laser_yaw_deg=math.degrees(math.atan2(world[1, 0], world[0, 0])),
                  max_translation_from_start_m=max((float(np.linalg.norm(r['xy_m'])) for r in report['pairs']), default=0.),
                  max_abs_yaw_from_start_deg=max((abs(r['yaw_deg']) for r in report['pairs']), default=0.),
                  median_processing_s=float(np.median(runtimes)), max_processing_s=max(runtimes))
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--laser-jsonl', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--resolve-small-cycles', action='store_true')
    args = parser.parse_args(argv)
    if args.laser_jsonl is None:
        print(json.dumps(dict(mode='offline-plan', opens_device=False, starts_motion=False)))
        return 0
    if args.output is None:
        parser.error('--laser-jsonl requires a new --output report file')
    # Exclusive creation also prevents overwriting the input or historical report.
    with args.output.open('x') as output:
        report = replay(args.laser_jsonl, resolve_small_cycles=args.resolve_small_cycles)
        output.write(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'pairs'}))
    return 0 if report['completed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
