"""Read-only finite ROS occupancy/trajectory recorder; default opens nothing."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np


def grid_from_message(msg, *, clearance=False):
    info = msg.info
    q, p = info.origin.orientation, info.origin.position
    resolution = float(info.resolution)
    if (not 0 < info.width <= 4000 or not 0 < info.height <= 4000
            or not math.isfinite(resolution) or resolution <= 0
            or not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w))
            or max(abs(q.x),abs(q.y),abs(q.z),abs(abs(q.w)-1),abs(p.z)) > 1e-6):
        raise ValueError('Expected finite axis-aligned 2D occupancy grid')
    data = np.asarray(msg.data)
    codes = [-1,0,50,100] if clearance else [-1,0,100]
    if data.size != info.width*info.height or not np.isin(data, codes).all():
        if clearance: raise ValueError('Invalid clearance grid')
        raise ValueError('Expected complete tri-state occupancy grid (-1/0/100)')
    stamp_ns = int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)
    if stamp_ns <= 0 or not msg.header.frame_id:
        raise ValueError('Missing map time/frame')
    return dict(grid=data.astype(np.int8).reshape(info.height,info.width), resolution_m=resolution,
        origin_xy_m=np.array([p.x,p.y]), frame_id=str(msg.header.frame_id), stamp_ns=stamp_ns,
        map_load_time_ns=int(info.map_load_time.sec)*10**9+int(info.map_load_time.nanosec))


def save_grid(path, grid):
    temporary = path.with_suffix('.tmp')
    with temporary.open('wb') as file:
        np.savez_compressed(file, **grid)
    temporary.replace(path)


def export_map(path, grid, trajectory=()):
    """ROS lower-left origin to image top-left, keeping unknown gray, no clearing."""
    from PIL import Image, ImageDraw
    data = grid['grid']
    pixels = np.full(data.shape, 205, np.uint8)
    pixels[data == 0], pixels[data == 100] = 254, 0
    image = Image.fromarray(np.flipud(pixels))
    image.save(path.with_suffix('.pgm'))
    origin = grid['origin_xy_m']; resolution = grid['resolution_m']
    path.with_suffix('.yaml').write_text(
        f'image: {path.name}.pgm\nmode: trinary\nresolution: {resolution:.12g}\n'
        f'origin: [{origin[0]:.12g}, {origin[1]:.12g}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    # The full PGM is loadable; this PNG adds the observed trajectory for viewing.
    image = image.convert('RGB').resize((data.shape[1]*2, data.shape[0]*2), Image.Resampling.NEAREST)
    draw = ImageDraw.Draw(image)
    points = []
    for row in trajectory:
        x, y = (np.asarray(row['xy_m'])-origin)/resolution
        points.append((float(2*x),float(2*(data.shape[0]-y))))
    if len(points) > 1: draw.line(points, fill=(30,100,230), width=3)
    for point, colour in ((points[:1], (20,190,70)), (points[-1:], (240,70,30))):
        if point:
            x,y = point[0]; draw.ellipse((x-4,y-4,x+4,y+4), fill=colour)
    image.save(path.with_suffix('.png'))


class MapArchive:
    def __init__(self, output):
        self.output = output
        output.mkdir(parents=True, exist_ok=False)
        (output/'snapshots').mkdir()
        self.latest, self.records, self.trajectory = {}, [], []
        self.frame_id = None
        self.index_file = (output/'maps.jsonl').open('w')
        self.trajectory_file = (output/'trajectory.jsonl').open('w')

    def add_grid(self, kind, msg):
        if kind not in ('occupancy', 'inflated'): raise ValueError('Unknown grid kind')
        grid = grid_from_message(msg)
        if self.frame_id is not None and grid['frame_id'] != self.frame_id:
            raise ValueError('Map coordinate frame changed')
        self.frame_id = grid['frame_id']
        if self.latest:
            first = next(iter(self.latest.values()))
            if (grid['map_load_time_ns'] != first['map_load_time_ns']
                    or grid['grid'].shape != first['grid'].shape
                    or grid['resolution_m'] != first['resolution_m']
                    or not np.array_equal(grid['origin_xy_m'],first['origin_xy_m'])):
                raise ValueError('Mapper restarted or grid geometry changed; start a new archive')
        if kind in self.latest and grid['stamp_ns'] <= self.latest[kind]['stamp_ns']:
            return  # Transient-local delivery can repeat; do not duplicate snapshots.
        path = self.output/'snapshots'/f'{kind}-{grid["stamp_ns"]}.npz'
        save_grid(path, grid)
        record = dict(kind=kind, file=str(path.relative_to(self.output)), stamp_ns=grid['stamp_ns'],
                      frame_id=grid['frame_id'])
        self.index_file.write(json.dumps(record)+'\n'); self.index_file.flush()
        self.records.append(record); self.latest[kind] = grid

    def add_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x,p.y,q.x,q.y,q.z,q.w)
        stamp = int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)
        if (not all(math.isfinite(v) for v in values) or stamp <= 0
                or abs(sum(v*v for v in values[2:])-1) > .01):
            raise ValueError('Invalid trajectory pose')
        frame = str(msg.header.frame_id)
        if self.frame_id is not None and frame != self.frame_id:
            raise ValueError('Trajectory/map frame mismatch')
        self.frame_id = frame
        if self.trajectory and stamp <= self.trajectory[-1]['stamp_ns']: return
        row = dict(stamp_ns=stamp, frame_id=frame, xy_m=[p.x,p.y],
                   yaw_rad=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        self.trajectory_file.write(json.dumps(row)+'\n'); self.trajectory_file.flush()
        self.trajectory.append(row)

    def close(self, error=None):
        self.index_file.close(); self.trajectory_file.close()
        try:
            for kind, grid in self.latest.items():
                save_grid(self.output/f'{kind}.npz', grid)
                export_map(self.output/kind, grid, self.trajectory)
        except Exception as exc:
            error = error or f'{type(exc).__name__}: {exc}'
        report = dict(completed=error is None and 'occupancy' in self.latest,
            error=error, snapshots=len(self.records), trajectory_points=len(self.trajectory),
            frame_id=self.frame_id, opens_device=False, starts_motion=False,
            map_topic='/grid_map/occupancy_grid', pose_topic='/localization/odom',
            encoding=dict(unknown=-1,free=0,occupied=100), snapshot_order='row-major [y,x]',
            original_snapshots_retained=True)
        (self.output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
        return report


def run(args):
    import rclpy
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    archive = MapArchive(args.output)
    rclpy.init(); node = rclpy.create_node('occupancy_archive')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    error = None
    try:
        for kind, topic in (('occupancy','occupancy_grid'),('inflated','inflated_grid')):
            node.create_subscription(OccupancyGrid, '/grid_map/'+topic,
                lambda msg,k=kind: archive.add_grid(k,msg), qos)
        node.create_subscription(Odometry, '/localization/odom', archive.add_pose, 100)
        end = time.monotonic()+args.seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        error = 'interrupted; saved received prefix'
    except Exception as exc:
        error = f'{type(exc).__name__}: {exc}'
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        report = archive.close(error)
    print(json.dumps(report))
    return 0 if report['completed'] else 1


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', action='store_true')
    p.add_argument('--output', type=Path)
    p.add_argument('--seconds', type=int, default=65)
    args = p.parse_args(argv)
    if not 1 <= args.seconds <= 1800: p.error('Duration must be 1..1800 seconds')
    if not args.run:
        print(json.dumps(dict(opens_device=False, starts_motion=False,
            outputs=['snapshots/*.npz','occupancy.npz','occupancy.pgm','occupancy.yaml',
                     'occupancy.png','inflated.npz','trajectory.jsonl']))); return 0
    if args.output is None: p.error('--run needs a new --output directory')
    return run(args)


if __name__ == '__main__': raise SystemExit(main())
