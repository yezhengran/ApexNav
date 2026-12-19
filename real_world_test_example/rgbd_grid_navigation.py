"""Camera-only acquisition and clearance checks on the live ROS occupancy grid."""
import argparse
import json
from pathlib import Path
import signal
import threading
import time

import numpy as np

from .action_execution import CollisionBlocked, MeasuredBlock, ObservedFloor, StopProbe, validate_pose, validate_grid_time
from .environment_pose import EnvironmentReceiver
from .map_archive import grid_from_message
from .sensor_geometry import CameraMount

# Installed body including protruding supports, in base_link.
LEFT, RIGHT, MARGIN = .435, .365, .08
# Only the estimated lateral overhangs changed. Keep the actual chassis length.
REVISED_LEFT, REVISED_RIGHT = .385, .315
COMPACT_HALF_WIDTH, STOCK_HALF_WIDTH = .20, .208
COMPACT_PLAN_MARGIN = .12
# Preference radius is independent of the swept-body check. Keep the
# original body-sized exclusion for the explicit hard-inflation profile.
INFLATION = .45
HARD_INFLATION = max(LEFT, RIGHT)+MARGIN
TOPIC = '/grid_map/occupancy_grid'
CLEARANCE_TOPIC = '/grid_map/rgbd_clearance'


class GridSensors(ObservedFloor):
    """Check the full moving footprint on the raw map, without double inflation."""
    self_mask = None

    def __init__(self,directory,*,measured_unknown=False,body_planning=False,blind_zone_free=False,
                 compact_body=False,near_free_m=0.,unknown_pivot=False):
        if compact_body and not (body_planning and measured_unknown):
            raise ValueError('Compact body requires body planning and independent clearance')
        if blind_zone_free and not (body_planning and measured_unknown):
            raise ValueError('Blind zones require the revised body and independent clearance grid')
        if not 0. <= near_free_m <= .30 or ((near_free_m or unknown_pivot) and not blind_zone_free):
            raise ValueError('Invalid near-field unknown-cell profile')
        self.near_free_m=near_free_m
        self.unknown_pivot=unknown_pivot
        self.blind_zone_free=blind_zone_free
        self.compact_body=compact_body
        self.last_clearance=None
        self.topic=CLEARANCE_TOPIC if measured_unknown else TOPIC
        left,right=(REVISED_LEFT,REVISED_RIGHT) if body_planning else (LEFT,RIGHT)
        if compact_body:
            left=right=COMPACT_HALF_WIDTH
        super().__init__(padding=MARGIN,left_extent=max(left,STOCK_HALF_WIDTH),
                         right_extent=max(right,STOCK_HALF_WIDTH))
        self.receiver=EnvironmentReceiver(Path(directory)/'environment-pose.json')
        self.current=None
        self.error=None
        self.node=None
        self.started_ns=time.time_ns()
        # Fixed operator-checked blind area at the initial pose only. Real hits
        # always take precedence. The region never follows the moving robot.
        if compact_body:
            # Use whole cells as in SDFMap2D. A sample at -.20-.40 can
            # otherwise round below the lower edge and add a spurious row.
            def axis(negative,positive):
                return range(-int(negative/self.resolution+1e-9),int(positive/self.resolution+1e-9))
            self.seed={(x,y) for x in axis(.21375+.4,.21375+.6) for y in axis(right+.4,left+.4)}
        else:
            self.seed=self.cells(np.stack(np.meshgrid(
                np.arange(-.21375-.4,.21375+.6,.0125),
                np.arange(-right-.4,left+.4,.0125)),axis=-1))

    def _lateral_extents(self, body_only):
        # The 8 mm difference between nominal and stock half-width is
        # included in the nominal 8 cm lateral budget. Never shrink the
        # physical coverage check, including while turning or retreating.
        if self.compact_body and not body_only:
            limit=COMPACT_HALF_WIDTH+self.padding
            return max(self.left_extent,limit),max(self.right_extent,limit)
        return super()._lateral_extents(body_only)

    def cells(self,points):
        a=np.floor(np.asarray(points).reshape(-1,2)/self.resolution)
        if not np.isfinite(a).all() or np.any(abs(a)>10000):
            raise StopProbe('Invalid footprint coordinates')
        a=np.ascontiguousarray(a,dtype=np.int32)
        return set(map(tuple,np.unique(a.view(np.int64)).view(np.int32).reshape(-1,2).tolist()))

    def start(self,node):
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.node=node
        node.create_subscription(OccupancyGrid,self.topic,self.receive,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def receive(self,msg):
        try:
            grid=grid_from_message(msg,clearance=self.topic==CLEARANCE_TOPIC)
            if (grid['frame_id']!='world' or grid['grid'].shape!=(400,400) or
                    not np.allclose(grid['origin_xy_m'],[-10,-10]) or
                    not np.isclose(grid['resolution_m'],self.resolution) or
                    grid['stamp_ns']<self.started_ns or
                    (self.current is not None and grid['stamp_ns']<=self.current['stamp_ns'])):
                raise StopProbe('Unexpected, stale or regressed occupancy grid')
            self.current=grid
        except Exception as exc:
            self.error=str(exc)

    def grid(self):
        if self.error: raise StopProbe(self.error)
        if self.node is None or self.node.count_publishers(self.topic)!=1 or self.current is None:
            raise StopProbe('Expected one live RGB-D occupancy map')
        return self.current

    def pose(self):
        self.receiver.sample()
        p=dict(self.receiver.status)
        if (p.get('scan_profile')!='rgbd_grid' or p.get('localization_mode')!='rgbd_direct'
                or p.get('source')!='rgbd'):
            raise StopProbe('Expected camera-only navigation pose')
        p['collision_stamp_s']=self.grid()['stamp_ns']*1e-9
        p['selection_hold']=self.receiver.snapshot.get('selection_hold',False)
        return p

    def _unsupported(self,pose,command,horizon,unknown,retreat):
        """Missing depth is not a hit. Check coverage only on newly entered ground."""
        if not self.blind_zone_free:
            return unknown if retreat else unknown-self.seed
        current=(*pose['xy_m'],pose['yaw_rad'])
        # Match SDFMap2D::markVisited at cell centres. The pivot rule is
        # transient: it must not turn unobserved space into a forward route.
        pivot=self.unknown_pivot and not retreat and command[0]==0 and command[1]!=0
        radius=1. if pivot else self.near_free_m
        if radius:
            x,y=current[:2]
            unknown={(i,j) for i,j in unknown if
                     ((i+.5)*self.resolution-x)**2+((j+.5)*self.resolution-y)**2>radius**2+1e-12}
            if not unknown:
                return set()
        if command[0]<0:
            # The startup rectangle cannot authorize a new rear strip.
            return unknown-self.footprint(*current)
        unresolved=unknown-self.seed
        if not unresolved or command==(0,0):
            return set()
        # The padding still vetoes measured obstacles. It need not have ground
        # pixels. A front camera also cannot see through the chassis itself.
        entering=self.swept_cells(pose,command,horizon,body_only=True)
        return (unresolved & entering)-self._footprints([current],body_only=True)

    def _clearance(self,pose,command,horizon,*,retreat=False):
        validate_pose(pose,time.monotonic())
        grid=self.grid()
        stamp=grid['stamp_ns']*1e-9
        validate_grid_time(pose,stamp,time.time())
        data=grid['grid']
        unknown=set()
        hit=None
        swept=self.swept_cells(pose,command,horizon)
        for x,y in swept:
            if not (-200<=x<200 and -200<=y<200):
                raise CollisionBlocked('Projected body outside occupancy grid')
            state=int(data[y+200,x+200])
            if state==-1:
                unknown.add((x,y))
            elif state in (50,100):
                if hit is None or state>hit[2]:
                    hit=(int(x),int(y),state)
            elif state!=0:
                raise StopProbe('Invalid clearance cell')
        unsupported=self._unsupported(pose,command,horizon,unknown,retreat) if unknown else set()
        missing=tuple(map(int,min(unsupported))) if unsupported else None
        self.last_clearance=dict(stamp_ns=grid['stamp_ns'],command=command,horizon_s=horizon,
            cells=len(swept),unknown=len(unknown),unsupported=len(unsupported),
            first_unsupported=missing,measured_hit=hit)
        # Never turn a stale snapshot or an unobserved strip into retreat evidence.
        validate_grid_time(pose,stamp,time.time())
        if hit is not None:
            x,y,state=hit
            raise MeasuredBlock(f'RGB-D footprint blocked at ({x},{y}), occupancy={state}')
        if missing:
            raise CollisionBlocked(f'No floor coverage for newly swept area at {missing}')

    def check(self,pose,command):
        self._clearance(pose,command,.6)

    def check_retreat(self,pose):
        self._clearance(pose,(-10,0),7.,retreat=True)

    def checked_continuous_command(self,pose,command):
        if pose.get('selection_hold'): return (0,0)
        self.check(pose,command)
        return command

    def close(self):
        self.receiver.close()


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--record',action='store_true')
    p.add_argument('--output',type=Path)
    p.add_argument('--calibration',type=Path)
    p.add_argument('--rgbd-interval-ms',type=int,choices=[100,200],default=200)
    p.add_argument('--robust-visual',action='store_true')
    p.add_argument('--visual-recovery',action='store_true')
    p.add_argument('--planar-odometry',action='store_true')
    args=p.parse_args(argv)
    if not args.record:
        print(json.dumps(dict(starts_camera=False,starts_motion=False,uses_lidar=False)))
        return 0
    if not args.output or not args.calibration:
        p.error('New output and camera calibration required')
    from .probe_sensors import ProbeSensors
    mount=CameraMount.from_dict(json.loads(args.calibration.read_text()),allow_diagnostic=True)
    args.output.mkdir(parents=True,exist_ok=False)
    sensors=ProbeSensors(args.output,navigation=True,visual_mount=mount,select_frames=True,
        scan_profile='rgbd_grid',robust_visual=args.robust_visual,visual_recovery=args.visual_recovery,
        rgbd_interval_ms=args.rgbd_interval_ms,planar_odometry=args.planar_odometry)
    quit_event=threading.Event()
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_:quit_event.set())
    try:
        sensors.start_camera()
        while not quit_event.wait(.1) and time.monotonic()-sensors.started<900:
            if sensors.camera_error or not sensors.camera_worker.is_alive():
                raise StopProbe(sensors.camera_error or 'Camera worker exited')
    finally:
        report=sensors.close()
        report['uses_lidar']=False
        (args.output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return 0 if report['completed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
