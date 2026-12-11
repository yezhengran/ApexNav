"""Bounded offline replay of front150 laser tracking; never opens hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .laser_tracking import LaserTracker
from .laser_registration import POLICIES
from .environment_pose import BasePose
from .record_static_sensors import validate_laser


def replay(path, registration_profile='front150_relaxed'):
    path=Path(path)
    if not path.is_file() or path.stat().st_size>12_000_000:raise ValueError('Expected finite saved laser data')
    raw=path.read_bytes();rows=[json.loads(line) for line in raw.splitlines()]
    count=sum(r.get('type')=='scan' for r in rows)
    if count not in (50,600):raise ValueError('Only complete 50/600-frame captures may be replayed')
    scans,_=validate_laser(raw,rows[1]['receive_wall_s'],rows[-2]['receive_wall_s'],scan_count=count)
    mount_path=Path(__file__).parent/'config/tracer_mini_laser_estimated.json'
    mount=json.loads(mount_path.read_text());converter=BasePose(mount)
    tracker=LaserTracker(rows[0],scan_count=count,scan_profile='front150',laser_mount=mount,
        registration_profile=registration_profile,keyframes=True,max_keyframe_scans=10,
        resolve_small_cycles=True,allow_resolution_fallback=True)
    poses=[];durations=[];error=None
    for row in scans:
        start=time.monotonic()
        try:poses.append(converter.convert(tracker.update(row,row['receive_monotonic_s'])))
        except Exception as exc:error=dict(index=row['index'],reason=f'{type(exc).__name__}: {exc}');break
        durations.append(time.monotonic()-start)
    return dict(mode='offline_replay',starts_motion=False,opens_device=False,live_freshness_verified=False,
        input=str(path),input_sha256=hashlib.sha256(raw).hexdigest(),
        mount_sha256=hashlib.sha256(mount_path.read_bytes()).hexdigest(),scan_profile='front150',
        registration_profile=registration_profile,total_scans=count,accepted_scans=len(poses),
        completed=len(poses)==count,error=error,poses=poses,
        p95_compute_s=float(np.percentile(durations,95)) if durations else None,
        source_sha256={name:hashlib.sha256((Path(__file__).parent/name).read_bytes()).hexdigest()
            for name in ('laser_registration.py','laser_sector.py','laser_tracking.py','environment_pose.py','replay_front150.py')})


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--laser-jsonl',type=Path);parser.add_argument('--output',type=Path)
    parser.add_argument('--registration-profile',choices=tuple(POLICIES),default='front150_relaxed')
    args=parser.parse_args(argv)
    if args.laser_jsonl is None:
        print(json.dumps(dict(mode='offline-plan',opens_device=False,starts_motion=False)));return 0
    if args.output is None:parser.error('Replay requires a new --output file')
    with args.output.open('x') as f:
        result=replay(args.laser_jsonl,args.registration_profile);f.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('poses','source_sha256')}))
    return 0 if result['completed'] else 1


if __name__=='__main__':raise SystemExit(main())
