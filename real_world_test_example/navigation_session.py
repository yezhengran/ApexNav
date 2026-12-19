"""One supervised, finite real ObjectNav task. Default prints a plan only.

Host owns RGB-D/URG; the ROS child owns planner, archive and the single CAN
executor. No retries, cached goal, simulated pose or replacement semantic score.
"""
import argparse
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

from .action_execution import MOTION_TOLERANCES
from .environment_pose import odometry_age_ms
from .laser_registration import POLICIES

ROOT = Path(__file__).resolve().parents[1]
LIMITS = dict(max_actions=64, max_forward_m=None, max_turn_deg=None,
              task_seconds=800, executor_seconds=840, sensor_seconds=900,
              max_linear_m_s=.03, max_angular_rad_s=.1)


def grid_inflation(soft, soft_radius_m=None, strict=False):
    from .rgbd_grid_navigation import INFLATION, HARD_INFLATION
    if strict:
        return .45
    if not soft:
        return HARD_INFLATION
    return INFLATION if soft_radius_m is None else soft_radius_m


def body_config(args):
    if not args.body_planning:
        return dict(compact_body=False,plan_clearance_m=None)
    from .rgbd_grid_navigation import (COMPACT_HALF_WIDTH, COMPACT_PLAN_MARGIN, STOCK_HALF_WIDTH,
                                       MARGIN, REVISED_LEFT, REVISED_RIGHT)
    left,right=(COMPACT_HALF_WIDTH,COMPACT_HALF_WIDTH) if args.compact_body else (REVISED_LEFT,REVISED_RIGHT)
    margin=COMPACT_PLAN_MARGIN if args.compact_body else .15
    return dict(compact_body=args.compact_body,plan_clearance_m=margin,candidate_frontiers=args.candidate_frontiers,
                frontier_approach=args.frontier_approach,
                nominal_sides_m=[left,right],stock_half_width_m=STOCK_HALF_WIDTH,
                plan_sides_m=[left+margin,right+margin],executor_sides_m=[left+MARGIN,right+MARGIN])


def tolerance_config(profile, grid=False, soft=False, soft_radius_m=None, strict=False):
    if grid:
        from .rgbd_grid_navigation import MARGIN
        return dict(motion_profile=profile,motion_tolerance=asdict(MOTION_TOLERANCES[profile]),
            registration_profile=None,registration_policy=None,body_clearance_m=MARGIN,
            grid_inflation_m=grid_inflation(soft,soft_radius_m,strict),strict_inflation=strict,
            initial_front_m=.6,initial_sides_rear_m=.4)
    registration = 'front150_navigation' if profile == 'navigation' else 'front150_relaxed'
    return dict(motion_profile=profile, motion_tolerance=asdict(MOTION_TOLERANCES[profile]),
        registration_profile=registration, registration_policy=asdict(POLICIES[registration]))


def planning_radius(mask, args):
    if args.control_mode != 'continuous':
        return .35
    margin = .04 if args.scene_policy == 'adaptive' else .08
    return max(mask.left_extent_m, mask.right_extent_m) + margin


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--rgbd-only', action=argparse.BooleanOptionalAction, default=None,
                   help='Use live RGB-D occupancy for planning and clearance, without opening the laser')
    p.add_argument('--directional-replan', action='store_true',
                   help='After a blocked pivot, search for paths starting in the other direction')
    p.add_argument('--async-can-receive', action=argparse.BooleanOptionalAction, default=None)
    p.add_argument('--recovery-seconds', type=int, choices=(3,6,12))
    p.add_argument('--async-mapping', action=argparse.BooleanOptionalAction, default=None,
                   help='Integrate RGB-D independently and plan on complete snapshots')
    p.add_argument('--body-planning',action=argparse.BooleanOptionalAction,default=None,
                   help='Check the complete swept body when selecting physical routes')
    p.add_argument('--compact-body', action='store_true',
                   help='Stock width only: 20 cm nominal sides, 12 cm planning and 8 cm live margins')
    p.add_argument('--blind-zone-free',action=argparse.BooleanOptionalAction,default=None,
                   help='Use inspected startup clearance and distinguish the current footprint from new ground')
    p.add_argument('--supervised-retreat',action='store_true',
                   help='Allow one short straight retreat only after separate onsite clearance at the stop')
    p.add_argument('--frontier-progress-s', type=float,
                   help='Progress window for keeping a frontier route (binary20 default 5 s, 0 restores periodic ranking)')
    p.add_argument('--isolated-residuals',action=argparse.BooleanOptionalAction,default=None,
                   help='Suppress transient islands of 1–3 cells in measured free space for planning')
    p.add_argument('--visited-radius-m', type=float,
                   help='Unknown cells around the base (flat room 0.30 m, other binary20 0.25 m, 0 disables)')
    p.add_argument('--horizontal-range-m', type=float,
                   help='Horizontal camera range for new occupancy evidence (default 3 m, 0 disables)')
    p.add_argument('--independent-target-range', action=argparse.BooleanOptionalAction, default=None,
                   help='Keep requested-class detections out to the RGB-D sensor limit beyond the grid cutoff')
    p.add_argument('--flat-room', action='store_true',
                   help='For verified level rooms only: discard below-floor outliers without a drop veto')
    p.add_argument('--planar-depth',action=argparse.BooleanOptionalAction,default=None,
                   help='Project depth from planar RGB-D odometry and the fixed mount in a flat room')
    p.add_argument('--planar-odometry',action=argparse.BooleanOptionalAction,default=None,
                   help='Integrate visual base motion in the floor plane with a fixed camera mount')
    p.add_argument('--unknown-pivot',action=argparse.BooleanOptionalAction,default=None,
                   help='Ignore only unknown cells within 1 m for zero-linear-speed turns')
    p.add_argument('--soft-inflation', action=argparse.BooleanOptionalAction, default=None,
                   help='Prefer routes outside inflation while keeping raw RGB-D footprint checks')
    p.add_argument('--strict-inflation', action='store_true',
                   help='Exclude the 45 cm band and search same-frontier detours with body and pivot checks')
    p.add_argument('--candidate-frontiers',action=argparse.BooleanOptionalAction,default=None,
                   help='Prefer reachable frontiers near eligible target candidates in strict RGB-D mode')
    p.add_argument('--frontier-approach',action=argparse.BooleanOptionalAction,default=None,
                   help='Use frontier routing to find reachable observation poses near the target')
    p.add_argument('--soft-radius-m', type=float, choices=(.30,.45),
                   help='RGB-D soft planning radius in metres (default 0.45, historical 0.30)')
    p.add_argument('--height-policy', choices=('binary20','observed20','floor20','legacy'),
                   help='Pure RGB-D: binary20 keeps measured cells known, older policies are available for replay')
    p.add_argument('--ground-free', action='store_true', help='Fill unknown cells from height-filtered floor returns')
    p.add_argument('--measured-approach', action='store_true', help='Plan and verify a 50 cm front-to-object gap')
    p.add_argument('--control-mode', choices=('continuous','discrete'), default='continuous')
    p.add_argument('--legacy-distance-limit', action='store_true',
                   help='Restore the 6 metre cumulative travel stop for replay')
    p.add_argument('--legacy-turn-limit', action='store_true',
                   help='Restore the historical cumulative 720 degree stop in pure RGB-D navigation')
    p.add_argument('--visual-recovery', action=argparse.BooleanOptionalAction, default=None,
                   help='Bounded zero-speed recovery for adaptive direct RGB-D navigation')
    p.add_argument('--robust-visual', action='store_true',
                   help='Filter repeated visual matches and adapt the RGB-D keyframe interval')
    p.add_argument('--rgbd-interval-ms', type=int, choices=(100,200),
                   help='Recording and mapping interval, independent of direct visual odometry')
    p.add_argument('--scene-policy', choices=('adaptive','classic'),
                   help='Frame selection and observation-based clearing, or the run 008 policy')
    p.add_argument('--navigation-style', choices=('smooth','classic'),
                   help='Smooth references, confirmed approaches and steering in continuous navigation')
    p.add_argument('--rgbd-assist', action='store_true',
                   help='Aid sparse lidar body motion with independently matched RGB-D frames')
    p.add_argument('--localization-source', choices=('lidar','rgbd'),
                   help='Adaptive smooth navigation defaults to RGB-D pose and map. Laser collision checks stay active.')
    p.add_argument('--occupancy-source', choices=('laser_front150','rgbd'),
                   help='Planning grid only. Explicit sensor overrides retain the legacy source selection rules.')
    p.add_argument('--ros-child', action='store_true', help=argparse.SUPPRESS)
    p.add_argument('--cloud-review', action='store_true', help='Requires this task\'s image-upload authorization')
    p.add_argument('--output', type=Path)
    p.add_argument('--calibration', type=Path)
    p.add_argument('--laser-self-mask', type=Path)
    p.add_argument('--budget-ledger', type=Path)
    p.add_argument('--overlay', type=Path)
    p.add_argument('--ffmpeg', type=Path)
    p.add_argument('--task-token', type=int)
    p.add_argument('--target', default='盆栽')
    p.add_argument('--detector-text', default='potted plant')
    p.add_argument('--tolerance-profile', choices=tuple(MOTION_TOLERANCES), default='navigation',
                   help='Navigation precision by default; strict restores the prior session tolerances')
    args = p.parse_args(argv)
    supports_smooth = args.control_mode == 'continuous' and args.tolerance_profile == 'navigation'
    if args.navigation_style is None:
        args.navigation_style = 'smooth' if supports_smooth else 'classic'
    if args.navigation_style == 'smooth' and not supports_smooth:
        p.error('Smooth style requires continuous mode and navigation tolerances')
    if args.scene_policy is None:
        args.scene_policy = 'adaptive' if args.navigation_style == 'smooth' else 'classic'
    if args.scene_policy == 'adaptive' and not supports_smooth:
        p.error('Adaptive scenes require continuous navigation')
    if (args.localization_source is None and args.occupancy_source in (None,'rgbd') and not args.rgbd_assist
            and args.navigation_style == 'smooth' and args.scene_policy == 'adaptive'):
        args.localization_source = args.occupancy_source = 'rgbd'
    args.localization_source = args.localization_source or 'lidar'
    args.occupancy_source = args.occupancy_source or 'laser_front150'
    if args.localization_source == 'rgbd' and (not supports_smooth or args.rgbd_assist
                                                or args.occupancy_source != 'rgbd'):
        p.error('Direct RGB-D requires continuous navigation and RGB-D occupancy without --rgbd-assist')
    if args.rgbd_only is None:
        args.rgbd_only=(args.localization_source=='rgbd' and args.scene_policy=='adaptive'
                        and args.laser_self_mask is None)
        if args.execute and args.rgbd_only:
            p.error('Explicit --rgbd-only required for camera-only motion after checking the blind area')
    if args.height_policy is None:
        args.height_policy='binary20' if args.rgbd_only else 'legacy'
    if args.height_policy!='legacy' and not args.rgbd_only:
        p.error('Height policy requires pure RGB-D navigation')
    if args.body_planning is None: args.body_planning=args.height_policy=='binary20'
    if args.body_planning and args.height_policy!='binary20':
        p.error('Full body planning requires pure RGB-D binary20')
    if args.compact_body and not args.body_planning:
        p.error('Compact body requires pure RGB-D binary20 body planning')
    if args.frontier_progress_s is None:
        args.frontier_progress_s=5. if args.height_policy=='binary20' else 0.
    if args.frontier_progress_s and (args.height_policy!='binary20' or
                                     not .5 <= args.frontier_progress_s < float('inf')):
        p.error('Frontier progress checks need binary20 and a finite interval of at least 0.5 s')
    if args.isolated_residuals is None: args.isolated_residuals=args.height_policy=='binary20'
    if args.isolated_residuals and args.height_policy!='binary20':
        p.error('Isolated residual suppression requires binary20')
    extended=args.flat_room and args.body_planning and args.blind_zone_free is not False
    radius_limit=.30 if extended else .25
    if args.visited_radius_m is None:
        args.visited_radius_m=radius_limit if args.height_policy=='binary20' else 0.
    if not 0. <= args.visited_radius_m <= radius_limit or (args.visited_radius_m and args.height_policy!='binary20'):
        p.error(f'Visited radius requires binary20 and a distance of 0–{radius_limit} metres')
    if args.blind_zone_free is None:
        args.blind_zone_free=args.body_planning and args.visited_radius_m>0.
    if args.blind_zone_free and not (args.body_planning and args.visited_radius_m>0.):
        p.error('Blind-zone handling requires binary20 body planning and the visited layer')
    observed = args.rgbd_only and args.height_policy in ('binary20','observed20')
    if args.directional_replan and not observed:
        p.error('Directional replanning requires binary20 or observed20 RGB-D navigation')
    if args.async_mapping is None: args.async_mapping=observed
    if args.horizontal_range_m is None: args.horizontal_range_m=3. if observed else 0.
    if (args.async_mapping or args.horizontal_range_m!=0.) and not observed:
        p.error('Asynchronous mapping and horizontal range need binary20 or observed20 RGB-D')
    if args.horizontal_range_m!=0. and not 1. <= args.horizontal_range_m <= 4.99:
        p.error('Horizontal range must be zero or 1–4.99 metres')
    if args.independent_target_range is None:
        args.independent_target_range=observed and args.horizontal_range_m>0.
    if args.independent_target_range and not (observed and args.horizontal_range_m>0.):
        p.error('Independent target range requires a range-limited physical RGB-D grid')
    if args.flat_room and args.height_policy!='binary20':
        p.error('Flat room requires pure RGB-D binary20')
    if args.planar_depth is None: args.planar_depth=args.flat_room
    if args.planar_depth and not args.flat_room:
        p.error('Fixed-height projection requires a verified flat room')
    if args.planar_odometry is None: args.planar_odometry=args.planar_depth
    if args.planar_odometry and not args.planar_depth:
        p.error('Planar odometry requires fixed-height projection on a level floor')
    # A 25 cm historical prior is planning-only. The extended disc also
    # applies to the live unknown-cell check, around the current pose only.
    args.near_free_m=args.visited_radius_m if args.visited_radius_m>.25 else 0.
    allow_pivot=args.flat_room and args.strict_inflation and args.blind_zone_free
    if args.unknown_pivot is None: args.unknown_pivot=allow_pivot
    if args.unknown_pivot and not allow_pivot:
        p.error('Unknown pivot cells require strict flat-room RGB-D blind-zone handling')
    if args.candidate_frontiers is None: args.candidate_frontiers=args.strict_inflation
    if args.candidate_frontiers and not args.strict_inflation:
        p.error('Candidate frontiers require strict physical inflation')
    if args.frontier_approach is None: args.frontier_approach=args.candidate_frontiers
    if args.frontier_approach and not args.candidate_frontiers:
        p.error('Observation-pose search requires strict candidate-guided exploration')
    if args.strict_inflation:
        if args.soft_inflation or not args.compact_body or not args.frontier_progress_s:
            p.error('Strict 45 cm planning requires compact RGB-D body tracking without soft inflation')
        args.soft_inflation=False
    if args.soft_inflation is None:
        args.soft_inflation=args.rgbd_only and args.height_policy!='legacy'
    if args.soft_inflation and (not args.rgbd_only or args.height_policy=='legacy'):
        p.error('Soft inflation requires pure RGB-D with a height-filtered clearance map')
    if args.soft_radius_m is not None and not args.soft_inflation:
        p.error('Soft radius requires soft RGB-D inflation')
    if args.rgbd_only:
        if args.laser_self_mask or args.rgbd_assist:
            p.error('Camera-only navigation cannot use a laser mask or laser pose assistance')
        args.ground_free=args.measured_approach=True
    if args.execute and (not args.cloud_review or (not args.rgbd_only and not args.laser_self_mask) or
            any(getattr(args,k) is None for k in ('output','calibration','budget_ledger','overlay'))):
        p.error('Execution needs output, calibration, ledger, overlay, review consent and a mask for laser modes')
    if args.ros_child and (not args.execute or not args.task_token or args.task_token <= 0):
        p.error('ROS child needs explicit execution and shared positive token')
    args.odom_max_age_ms = odometry_age_ms(args.localization_source, args.scene_policy == 'adaptive')
    direct = args.odom_max_age_ms == 400 and args.navigation_style == 'smooth'
    if (args.ground_free or args.measured_approach) and not direct:
        p.error('Floor mapping and measured approach require smooth adaptive direct RGB-D')
    if args.visual_recovery is None:
        args.visual_recovery = direct
    extended = args.async_mapping and args.visual_recovery
    if args.async_can_receive is None: args.async_can_receive=extended
    if (args.async_can_receive or args.recovery_seconds is not None) and not extended:
        p.error('Independent CAN reception and recovery settings require asynchronous RGB-D recovery')
    if args.recovery_seconds is None:
        args.recovery_seconds = (12 if extended else 3) if args.visual_recovery else 0
    if args.rgbd_interval_ms is None:
        args.rgbd_interval_ms = 200 if direct else 100
    # Leave time for pose pairing, grid publication and transport inside the
    # unchanged 400 ms age bound. The host archive keeps its own interval.
    args.map_interval_ms = 100 if args.rgbd_only and args.visual_recovery else args.rgbd_interval_ms
    if (args.visual_recovery or args.robust_visual or args.rgbd_interval_ms != 100) and not direct:
        p.error('Timed visual recovery and RGB-D sampling require smooth adaptive direct RGB-D')
    if args.supervised_retreat and not (args.body_planning and args.directional_replan and
                                         args.visual_recovery and args.async_can_receive):
        p.error('Supervised retreat requires body planning, directional replanning and asynchronous feedback')
    args.limits = LIMITS.copy()
    if not args.rgbd_only or args.control_mode != 'continuous' or args.legacy_distance_limit:
        args.limits['max_forward_m'] = 6.
    if not args.rgbd_only or args.control_mode != 'continuous' or args.legacy_turn_limit:
        args.limits['max_turn_deg'] = 720.
    return args


class Children:
    def __init__(self, output):
        self.output = output
        self.items = {}
        self.exits = {}
        self.closing = False

    def interrupt(self, *_):
        # A sensor failure may already have started ROS shutdown when the
        # host sends its own stop request. Finish bounded waits and exports.
        if not self.closing:
            self.closing = True
            raise KeyboardInterrupt()

    def launch(self, name, command, **kwargs):
        log = (self.output/(name+'.log')).open('w')
        proc = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True, **kwargs)
        self.items[name] = (proc, log)
        return proc

    def alive(self, names):
        for name in names:
            if self.items[name][0].poll() is not None:
                raise RuntimeError(name+' exited before navigation finished')

    def stop(self, name, timeout=6):
        if name not in self.items or name in self.exits: return
        proc, log = self.items[name]
        forced = False
        if proc.poll() is None:
            try: os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError: pass
            try: proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                forced = True
                try: os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError: pass
                proc.wait(timeout=2)
        self.exits[name] = dict(exit_code=proc.returncode, forced=forced)
        log.close()


def module(name, *args):
    return [sys.executable, '-m', 'real_world_test_example.'+name, *map(str,args)]


def acquisition_command(args):
    common=[*(['--visual-recovery'] if args.visual_recovery else []),
            '--rgbd-interval-ms',args.rgbd_interval_ms,
            *(['--robust-visual'] if args.robust_visual else []),'--output',args.output/'sensors']
    if args.rgbd_only:
        return module('rgbd_grid_navigation','--record','--calibration',args.calibration,
                      *(['--planar-odometry'] if args.planar_odometry else []),*common)
    visual=args.localization_source=='rgbd'
    return module('lidar_navigation','--record','--scans',9000,*common,
        *(['--select-frames'] if args.scene_policy == 'adaptive' else []),
        *(['--adaptive-keyframes'] if not visual and args.navigation_style == 'smooth' else []),
        *(['--visual-calibration',args.calibration,'--allow-diagnostic-calibration'] if visual else []),
        *(['--assist-calibration',args.calibration,'--allow-diagnostic-calibration'] if args.rgbd_assist else []),
        '--registration-profile',tolerance_config(args.tolerance_profile)['registration_profile'],'--with-camera')


def wait_file(path, children, required, seconds):
    end = time.monotonic()+seconds
    while not path.is_file():
        children.alive(required)
        if time.monotonic() > end: raise RuntimeError('Startup expired: '+path.name)
        time.sleep(.05)


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else None


def visited_map_args(radius, calibration):
    """Use the same rigid mount as the exposure-time camera bridge."""
    if not radius:
        return []
    from .sensor_geometry import CameraMount
    from .target_perception import quaternion_matrix
    mount=CameraMount.from_dict(read_json(calibration), allow_diagnostic=True)
    origin=-quaternion_matrix(mount.quaternion).T @ mount.translation
    return [f'visited_radius_m:={radius}',
            *(f'base_in_optical_{axis}:={value}' for axis,value in zip('xyz',origin))]


def ros_run(args):
    import numpy as np
    root = args.output
    output = root/'ros'; output.mkdir(exist_ok=True)
    children = Children(output)
    started = time.monotonic(); error = None
    inflation = None
    sensors = root/'sensors'
    visual = args.localization_source == 'rgbd'
    recovery = ['--visual-recovery'] if args.visual_recovery else []
    adaptive = args.scene_policy == 'adaptive'
    depth_clearing = adaptive and args.occupancy_source == 'rgbd'
    bridges = ['camera-bridge'] if visual else ['camera-bridge','laser-bridge']
    with np.load(sensors/'frames/0000.npz', allow_pickle=False) as frame:
        k = frame['intrinsic'].reshape(3,3)
    old = {}
    try:
        for sig in (signal.SIGINT,signal.SIGTERM):
            old[sig] = signal.signal(sig,children.interrupt)
        children.launch('archive', module('map_archive','--run','--output',root/'maps','--seconds',870))
        if not visual:
            children.launch('laser-bridge', module('lidar_mapping_node','--run','--sensor-directory',sensors,'--seconds',865))
        children.launch('camera-bridge', module('sensor_node','--run',
            *recovery, '--rgbd-interval-ms',args.map_interval_ms,
            *(['--dynamic-depth'] if depth_clearing else []),
            *(['--planar-depth'] if args.planar_depth else []),
            *(['--direct-visual'] if visual else ['--camera-only']),
            *(['--publish-map-depth'] if not visual and args.occupancy_source == 'rgbd' else []),
            '--environment-pose',sensors/'environment-pose.json','--calibration',args.calibration,
            '--allow-diagnostic-calibration','--output',root/'camera-bridge','--seconds',865))
        # Check idle command processes before starting our own planner.
        children.launch('executor', module('action_executor_node','--execute','--navigation-session',
            *recovery,
            *(['--dynamic-obstacles'] if adaptive else []),
            '--localization-source',args.localization_source,
            *(['--continuous','--defer-can-until-hold'] if args.control_mode == 'continuous' else []),
            *(['--smooth-tracking'] if args.navigation_style == 'smooth' else []),
            '--motion-profile',args.tolerance_profile,
            *(['--async-can-receive'] if args.async_can_receive else []),
            *(['--recovery-seconds',args.recovery_seconds] if args.visual_recovery else []),
            *(['--body-planning'] if args.body_planning else []),
            *(['--compact-body'] if args.compact_body else []),
            *(['--blind-zone-free'] if args.blind_zone_free else []),
            *(['--near-free-m',str(args.near_free_m)] if args.near_free_m else []),
            *(['--unknown-pivot'] if args.unknown_pivot else []),
            *(['--supervised-retreat'] if args.supervised_retreat else []),
            *(['--measured-unknown'] if args.height_policy!='legacy' else []),
            '--task-token',args.task_token,'--sensor-directory',sensors,'--output',root/'executor',
            *(['--collision-source','rgbd-grid','--scan-profile','rgbd_grid'] if args.rgbd_only else
              ['--collision-source','lidar-plane','--scan-profile','front150','--laser-self-mask',args.laser_self_mask]),
            '--initial-clearance-m',.4,'--padding',.08,
            '--max-actions',args.limits['max_actions'],
            *(['--no-distance-limit'] if args.limits['max_forward_m'] is None else
              ['--max-forward-m',args.limits['max_forward_m']]),
            *(['--no-turn-limit'] if args.limits['max_turn_deg'] is None else
              ['--max-turn-deg',args.limits['max_turn_deg']]),
            '--seconds',args.limits['executor_seconds']))
        marker = 'standby.json' if args.control_mode == 'continuous' else 'ready.json'
        wait_file(root/'executor'/marker, children, ['executor',*bridges], 10)
        if args.rgbd_only:
            inflation=grid_inflation(args.soft_inflation,args.soft_radius_m,args.strict_inflation)
        else:
            from .laser_self_mask import LaserSelfMask
            mask=LaserSelfMask(args.laser_self_mask, read_json(sensors/'laser-mount.json'))
            inflation=planning_radius(mask, args)
        children.launch('planner', ['ros2','launch','exploration_manager','objectnav_physical.launch.py',
            *visited_map_args(args.visited_radius_m,args.calibration),
            *(['body_planning:=true'] if args.body_planning else []),
            *(['compact_body:=true'] if args.compact_body else []),
            *(['blind_zone_free:=true'] if args.blind_zone_free else []),
            *(['independent_target_range:=true'] if args.independent_target_range else []),
            *(['flat_room:=true'] if args.flat_room else []),
            *(['supervised_retreat:=true'] if args.supervised_retreat else []),
            *(['isolated_residuals:=true'] if args.isolated_residuals else []),
            *([f'frontier_progress_s:={args.frontier_progress_s}'] if args.frontier_progress_s else []),
            *(['async_mapping:=true'] if args.async_mapping else []),
            *([f'horizontal_range_m:={args.horizontal_range_m}'] if args.horizontal_range_m else []),
            *(['height_policy:='+args.height_policy] if args.height_policy!='legacy' else []),
            *(['visual_recovery:=true'] if args.visual_recovery else []),
            *(['dynamic_depth:=true'] if depth_clearing else []),
            *(['ground_free:=true'] if args.ground_free else []),
            *(['measured_approach:=true'] if args.measured_approach else []),
            *(['soft_inflation:=true'] if args.soft_inflation else []),
            *(['strict_inflation:=true'] if args.strict_inflation else []),
            *(['candidate_frontiers:=true'] if args.candidate_frontiers else []),
            *(['frontier_approach:=true'] if args.frontier_approach else []),
            *(['unknown_pivot:=true'] if args.unknown_pivot else []),
            *(['turn_replan:=true'] if args.rgbd_only else []),
            *(['directional_replan:=true'] if args.directional_replan else []),
            *([f'odom_max_age_ms:={args.odom_max_age_ms}'] if visual and adaptive else []),
            f'stabilize_approach:={str(args.navigation_style == "smooth").lower()}',
            f'occupancy_source:={args.occupancy_source}',
            f'planning_inflation:={inflation}',f'continuous:={str(args.control_mode == "continuous").lower()}',f'fx_:={k[0,0]}',f'fy_:={k[1,1]}',f'cx_:={k[0,2]}',f'cy_:={k[1,2]}'])
        task = children.launch('objectnav', module('objectnav_node','--run','--navigate',
            *recovery,
            *(['--require-dynamic-depth'] if depth_clearing else []),
            *(['--require-async-mapping'] if args.async_mapping else []),
            *(['--recovery-seconds',args.recovery_seconds] if args.visual_recovery else []),
            *(['--require-visited-radius-m',args.visited_radius_m] if args.visited_radius_m else []),
            *(['--require-body-planning'] if args.body_planning else []),
            *(['--require-compact-body'] if args.compact_body else []),
            *(['--require-blind-zone-free'] if args.blind_zone_free else []),
            *(['--require-independent-target-range'] if args.independent_target_range else []),
            *(['--require-flat-room'] if args.flat_room else []),
            *(['--require-supervised-retreat'] if args.supervised_retreat else []),
            *(['--require-isolated-residuals'] if args.isolated_residuals else []),
            *(['--require-frontier-progress-s',args.frontier_progress_s] if args.frontier_progress_s else []),
            *(['--require-horizontal-range-m',args.horizontal_range_m] if args.horizontal_range_m else []),
            *(['--require-height-policy',args.height_policy] if args.height_policy!='legacy' else []),
            *(['--require-ground-free'] if args.ground_free else []),
            *(['--require-measured-approach'] if args.measured_approach else []),
            *(['--require-soft-inflation'] if args.soft_inflation else []),
            *(['--require-strict-inflation'] if args.strict_inflation else []),
            *(['--require-candidate-frontiers'] if args.candidate_frontiers else []),
            *(['--require-frontier-approach'] if args.frontier_approach else []),
            *(['--require-unknown-pivot'] if args.unknown_pivot else []),
            *(['--require-turn-replan'] if args.rgbd_only else []),
            *(['--require-directional-replan'] if args.directional_replan else []),
            *(['--continuous'] if args.control_mode == 'continuous' else []),
            *(['--require-stable-approach'] if args.navigation_style == 'smooth' else []),
            '--target',args.target,'--detector-text',args.detector_text,'--category','potted plant',
            '--task-token',args.task_token,'--budget-ledger',args.budget_ledger,'--budget-cny',1,
            '--task-timeout',args.limits['task_seconds'],'--output',root/'objectnav'))
        while task.poll() is None:
            # The semantic node writes its result before broadcasting STOP;
            # executor shutdown may finish before that node exits DDS.
            if children.items['executor'][0].poll() is not None and (root/'objectnav/result.json').is_file():
                task.wait(timeout=3)
                break
            children.alive(['executor','planner',*bridges,'archive'])
            if time.monotonic()-started > 850: raise RuntimeError('Whole-task deadline')
            time.sleep(.1)
        if task.returncode: raise RuntimeError('ObjectNav ended with an error; see objectnav.log')
    except (Exception, KeyboardInterrupt) as exc:
        error = f'{type(exc).__name__}: {exc}'
    finally:
        children.closing = True
        # Stop the semantic producer, then CAN, before releasing any sensors.
        for name in ('objectnav','executor','planner','camera-bridge','laser-bridge','archive'):
            children.stop(name)
        executor = read_json(root/'executor/summary.json') or {}
        planner = read_json(root/'objectnav/result.json') or {}
        report = dict(error=error, seconds=time.monotonic()-started, children=children.exits,
            planner_reported_arrival=planner.get('planner_result')==4,
            stationary_feedback_verified=executor.get('final_stop',{}).get('stationary_feedback_verified',False),
            physical_arrival_requires_observation=True, limits=args.limits, control_mode=args.control_mode,
            map_interval_ms=args.map_interval_ms, height_policy=args.height_policy, soft_inflation=args.soft_inflation,
            body_planning=args.body_planning, blind_zone_free=args.blind_zone_free, supervised_retreat=args.supervised_retreat,
            **body_config(args), planar_depth=args.planar_depth, near_free_m=args.near_free_m,
            unknown_pivot=args.unknown_pivot, planar_odometry=args.planar_odometry,
            directional_replan=args.directional_replan, frontier_progress_s=args.frontier_progress_s, isolated_residuals=args.isolated_residuals,
            async_mapping=args.async_mapping, async_can_receive=args.async_can_receive,
            horizontal_range_m=args.horizontal_range_m, independent_target_range=args.independent_target_range,
            flat_room=args.flat_room, visited_radius_m=args.visited_radius_m, recovery_seconds=args.recovery_seconds,
            rgbd_only=args.rgbd_only, collision_source='rgbd-grid' if args.rgbd_only else 'lidar-plane',
            navigation_style=args.navigation_style, localization_source=args.localization_source,
            scene_policy=args.scene_policy, planning_inflation_m=inflation, odom_max_age_ms=args.odom_max_age_ms,
            ground_free=args.ground_free, measured_approach=args.measured_approach,
            visual_recovery=args.visual_recovery, robust_visual=args.robust_visual, rgbd_interval_ms=args.rgbd_interval_ms,
            occupancy_source=args.occupancy_source, rgbd_assist=args.rgbd_assist,
            **tolerance_config(args.tolerance_profile,args.rgbd_only,args.soft_inflation,args.soft_radius_m,args.strict_inflation))
        (output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
        for sig, handler in old.items(): signal.signal(sig,handler)
    print(json.dumps(report), flush=True)
    return 0 if error is None else 1


def container_path(path):
    return Path('/workspace/ApexNav')/path.resolve().relative_to(ROOT)


def host_run(args):
    import fcntl
    # Host lock complements the container's CAN lock and stays held through cleanup.
    lock = Path('/tmp/apexnav-navigation-session.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    for key in ('output','calibration','laser_self_mask','budget_ledger','overlay'):
        if getattr(args,key) is None: continue
        setattr(args,key,getattr(args,key).resolve())
    for path in (args.output,args.calibration,args.laser_self_mask,args.budget_ledger,args.overlay):
        if path is None: continue
        container_path(path)  # Refuse paths that cannot be the same bind-mounted file.
    args.output.mkdir(parents=True,exist_ok=False)
    children = Children(args.output); started = time.monotonic(); error = None
    token = args.task_token or time.time_ns()
    files = [*list((ROOT/'real_world_test_example').glob('*.py')),
        ROOT/'src/planner/exploration_manager/include/exploration_manager/body_route.h',
        ROOT/'src/planner/exploration_manager/include/exploration_manager/swept_search.h',
        ROOT/'src/planner/exploration_manager/include/exploration_manager/frontier_recovery.h',
        ROOT/'src/planner/exploration_manager/include/exploration_manager/frontier_progress.h',
        ROOT/'src/planner/exploration_manager/include/exploration_manager/exploration_manager.h',
        ROOT/'src/planner/exploration_manager/src/exploration_manager.cpp',
        ROOT/'src/planner/exploration_manager/config/tracer_mini.yaml',
        ROOT/'src/planner/exploration_manager/src/exploration_fsm.cpp',
        ROOT/'src/planner/exploration_manager/include/exploration_manager/exploration_fsm.h',
        ROOT/'src/planner/exploration_manager/include/exploration_manager/approach_stability.h',
        ROOT/'src/planner/exploration_manager/include/exploration_manager/physical_approach.h',
        ROOT/'src/planner/plan_env/include/plan_env/physical_evidence.h',
        ROOT/'src/planner/plan_env/include/plan_env/tracer_footprint.h',
        ROOT/'src/planner/plan_env/include/plan_env/object_map2d.h',
        ROOT/'src/planner/plan_env/include/plan_env/isolated_residual.h',
        ROOT/'src/planner/plan_env/include/plan_env/sdf_map2d.h',
        ROOT/'src/planner/plan_env/include/plan_env/frontier_map2d.h',
        ROOT/'src/planner/plan_env/src/map_ros.cpp',
        ROOT/'src/planner/plan_env/src/sdf_map2d.cpp',
        ROOT/'src/planner/plan_env/msg/ContinuousRoute.msg',
        ROOT/'src/planner/plan_env/msg/ContinuousStatus.msg',
        ROOT/'src/planner/exploration_manager/launch/objectnav_physical.launch.py',
        args.calibration,args.overlay,
        args.overlay.parent/'exploration_manager/lib/exploration_manager/exploration_node']
    if not args.rgbd_only:
        files.extend([args.laser_self_mask,ROOT/'real_world_test_example/urg_capture.c',
            ROOT/'experiment_notes/tracer-mini-bringup-20261207/urg-sdk/urg_capture_navigation.json'])
    if args.scene_policy == 'adaptive' and args.occupancy_source == 'rgbd':
        lib = args.overlay.parent/'plan_env/lib/libplan_env_lib.so'
        launch = args.overlay.parent/'exploration_manager/share/exploration_manager/launch/objectnav_physical.launch.py'
        if not lib.is_file() or 'map_ros/dynamic_depth' not in launch.read_text():
            raise RuntimeError('Use the dynamic-depth overlay before starting sensors')
        if args.localization_source == 'rgbd' and 'navigation.odom_max_age_ms' not in launch.read_text():
            raise RuntimeError('Use the visual odometry 400 ms overlay before starting sensors')
        if args.visual_recovery and 'navigation.visual_recovery' not in launch.read_text():
            raise RuntimeError('Use the visual recovery overlay before starting sensors')
        if ((args.async_mapping and 'map_ros/async_mapping' not in launch.read_text()) or
                (args.horizontal_range_m and 'map_ros/horizontal_range_m' not in launch.read_text())):
            raise RuntimeError('Use the asynchronous RGB-D and horizontal range overlay before starting sensors')
        if args.blind_zone_free and 'map_ros/blind_zone_free' not in launch.read_text():
            raise RuntimeError('Rebuild the RGB-D blind-zone overlay before motion')
        for option in ('independent_target_range','flat_room'):
            if getattr(args,option) and 'map_ros/'+option not in launch.read_text():
                raise RuntimeError('Rebuild the RGB-D overlay for '+option+' before motion')
        if args.supervised_retreat and 'navigation.supervised_retreat' not in launch.read_text():
            raise RuntimeError('Rebuild the physical planner with supervised retreat support')
        if args.body_planning and 'navigation.body_planning' not in launch.read_text():
            raise RuntimeError('Rebuild the physical planner with body planning support')
        if args.compact_body and 'navigation.compact_body' not in launch.read_text():
            raise RuntimeError('Rebuild the physical planner with compact body support')
        if args.frontier_progress_s and 'navigation.frontier_progress_s' not in launch.read_text():
            raise RuntimeError('Use the frontier progress overlay before starting sensors')
        if args.isolated_residuals and 'map_ros/isolated_residuals' not in launch.read_text():
            raise RuntimeError('Use the isolated residuals overlay before starting sensors')
        if args.visited_radius_m and 'visited_radius_m' not in launch.read_text():
            raise RuntimeError('Use the visited-radius mapping overlay before starting sensors')
        if args.height_policy in ('binary20','observed20') and args.height_policy not in launch.read_text():
            raise RuntimeError(f'Use a {args.height_policy} mapping overlay before starting sensors')
        if args.candidate_frontiers and 'navigation.candidate_frontiers' not in launch.read_text():
            raise RuntimeError('Rebuild the candidate-guided frontier planner before starting sensors')
        if args.frontier_approach and 'navigation.frontier_approach' not in launch.read_text():
            raise RuntimeError('Rebuild the observation-pose planner before starting sensors')
        if (args.unknown_pivot or args.near_free_m) and 'navigation.unknown_pivot' not in launch.read_text():
            raise RuntimeError('Rebuild the flat-room pivot overlay before starting sensors')
        if args.strict_inflation and 'navigation.strict_inflation' not in launch.read_text():
            raise RuntimeError('Rebuild the 45 cm strict planner overlay')
        if args.soft_inflation or args.strict_inflation:
            search=args.overlay.parent/'path_searching/lib/libpath_searching.so'
            if not search.is_file() or 'navigation.soft_inflation' not in launch.read_text():
                raise RuntimeError('Use the soft inflation overlay before starting sensors')
            files.extend([search, ROOT/'src/planner/plan_env/include/plan_env/inflation_cost.h',
                ROOT/'src/planner/plan_env/src/frontier_map2d.cpp',
                ROOT/'src/planner/plan_env/src/object_map2d.cpp',
                ROOT/'src/planner/path_searching/include/path_searching/astar2d.h',
                ROOT/'src/planner/path_searching/src/astar2d.cpp',
                ROOT/'src/planner/exploration_manager/include/exploration_manager/exploration_manager.h',
                ROOT/'src/planner/exploration_manager/src/exploration_manager.cpp'])
        if ((args.height_policy!='legacy' and 'map_ros/height_policy' not in launch.read_text()) or
                (args.rgbd_only and 'navigation.turn_replan' not in launch.read_text()) or
                (args.directional_replan and 'navigation.directional_replan' not in launch.read_text()) or
                (args.ground_free and 'map_ros/ground_free' not in launch.read_text()) or
                (args.measured_approach and 'navigation.measured_approach' not in launch.read_text())):
            raise RuntimeError('Use a matching floor mapping / measured approach overlay before starting sensors')
        files.extend([lib,launch,ROOT/'src/planner/plan_env/include/plan_env/map_ros.h'])
    source = dict(git_sha=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        scene_policy=args.scene_policy, odom_max_age_ms=args.odom_max_age_ms,
        map_interval_ms=args.map_interval_ms, height_policy=args.height_policy, soft_inflation=args.soft_inflation,
        body_planning=args.body_planning, blind_zone_free=args.blind_zone_free, supervised_retreat=args.supervised_retreat,
        **body_config(args), planar_depth=args.planar_depth, near_free_m=args.near_free_m,
        unknown_pivot=args.unknown_pivot, planar_odometry=args.planar_odometry,
        directional_replan=args.directional_replan, frontier_progress_s=args.frontier_progress_s, isolated_residuals=args.isolated_residuals,
        async_mapping=args.async_mapping, async_can_receive=args.async_can_receive,
        horizontal_range_m=args.horizontal_range_m, independent_target_range=args.independent_target_range,
        flat_room=args.flat_room, visited_radius_m=args.visited_radius_m, recovery_seconds=args.recovery_seconds,
        ground_free=args.ground_free, measured_approach=args.measured_approach,
        visual_recovery=args.visual_recovery, robust_visual=args.robust_visual, rgbd_interval_ms=args.rgbd_interval_ms,
        navigation_style=args.navigation_style, localization_source=args.localization_source,
        sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        limits=args.limits, control_mode=args.control_mode, task_token=token, target=args.target,
        rgbd_only=args.rgbd_only, scan_profile='rgbd_grid' if args.rgbd_only else 'front150',
        occupancy_source=args.occupancy_source, rgbd_assist=args.rgbd_assist,
        **tolerance_config(args.tolerance_profile,args.rgbd_only,args.soft_inflation,args.soft_radius_m,args.strict_inflation),
        cloud_review=True, budget_ledger=str(args.budget_ledger), shared_objectnav=True)
    (args.output/'source.json').write_text(json.dumps(source,ensure_ascii=False,indent=2)+'\n')
    old = {}
    try:
        for sig in (signal.SIGINT,signal.SIGTERM): old[sig]=signal.signal(sig,children.interrupt)
        visual = args.localization_source == 'rgbd'
        children.launch('sensors',acquisition_command(args))
        wait_file(args.output/'sensors/frames/0000.npz',children,['sensors'],8)
        if not args.rgbd_only: wait_file(args.output/'sensors/laser-scan.json',children,['sensors'],5)
        if visual:
            wait_file(args.output/'sensors/environment-pose.json',children,['sensors'],5)
            if (read_json(args.output/'sensors/environment-pose.json')['state'] != 'tracking'
                    or (not args.rgbd_only and read_json(args.output/'sensors/laser-scan.json')['state'] != 'scanning')):
                raise RuntimeError('Visual odometry or collision scan not ready')
        child_args = ['--execute','--ros-child','--cloud-review','--task-token',str(token),
            '--height-policy',args.height_policy,
            '--async-mapping' if args.async_mapping else '--no-async-mapping',
            '--async-can-receive' if args.async_can_receive else '--no-async-can-receive',
            *(['--recovery-seconds',str(args.recovery_seconds)] if args.async_mapping and args.visual_recovery else []),
            '--horizontal-range-m',str(args.horizontal_range_m),
            '--independent-target-range' if args.independent_target_range else '--no-independent-target-range',
            *(['--flat-room'] if args.flat_room else []),
            '--planar-depth' if args.planar_depth else '--no-planar-depth',
            '--planar-odometry' if args.planar_odometry else '--no-planar-odometry',
            '--unknown-pivot' if args.unknown_pivot else '--no-unknown-pivot',
            '--visited-radius-m',str(args.visited_radius_m),
            '--isolated-residuals' if args.isolated_residuals else '--no-isolated-residuals',
            '--body-planning' if args.body_planning else '--no-body-planning',
            *(['--compact-body'] if args.compact_body else []),
            '--blind-zone-free' if args.blind_zone_free else '--no-blind-zone-free',
            *(['--supervised-retreat'] if args.supervised_retreat else []),
            '--frontier-progress-s',str(args.frontier_progress_s),
            '--soft-inflation' if args.soft_inflation else '--no-soft-inflation',
            *(['--strict-inflation'] if args.strict_inflation else []),
            '--candidate-frontiers' if args.candidate_frontiers else '--no-candidate-frontiers',
            '--frontier-approach' if args.frontier_approach else '--no-frontier-approach',
            *(['--soft-radius-m',str(args.soft_radius_m)] if args.soft_radius_m is not None else []),
            *(['--rgbd-only'] if args.rgbd_only else []),
            *(['--directional-replan'] if args.directional_replan else []),
            *(['--legacy-turn-limit'] if args.legacy_turn_limit else []),
            *(['--legacy-distance-limit'] if args.legacy_distance_limit else []),
            *(['--ground-free'] if args.ground_free else []),
            *(['--measured-approach'] if args.measured_approach else []),
            '--visual-recovery' if args.visual_recovery else '--no-visual-recovery',
            *(['--robust-visual'] if args.robust_visual else []),
            '--rgbd-interval-ms',str(args.rgbd_interval_ms),
            '--scene-policy',args.scene_policy,
            '--localization-source',args.localization_source,
            '--navigation-style',args.navigation_style,
            '--occupancy-source',args.occupancy_source, *(['--rgbd-assist'] if args.rgbd_assist else []),
            '--tolerance-profile',args.tolerance_profile,'--control-mode',args.control_mode,
            '--target',args.target,'--detector-text',args.detector_text]
        for flag in ('output','calibration','laser-self-mask','budget-ledger','overlay'):
            if flag=='laser-self-mask' and args.rgbd_only: continue
            child_args.extend(['--'+flag,str(container_path(getattr(args,flag.replace('-','_'))))])
        command = ('source /opt/ros/jazzy/setup.bash && source '+shlex.quote(str(container_path(args.overlay)))+
            ' && cd /workspace/ApexNav && export ROS_DOMAIN_ID=197 ROS_LOG_DIR=/tmp/apexnav-navigation-session'
            ' OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1'
            ' APEXNAV_GDINO_URL=http://127.0.0.1:12181/gdino APEXNAV_SAM_URL=http://127.0.0.1:12183/mobile_sam'
            ' APEXNAV_BLIP2_URL=http://127.0.0.1:12182/blip2itm'
            ' && exec /opt/apexnav_venv/bin/python -m real_world_test_example.navigation_session '+shlex.join(child_args))
        ros = children.launch('ros', ['docker','exec','apexnav-jazzy-egl','/usr/bin/timeout',
            '--signal=INT','--kill-after=20s','880s','bash','-lc',command])
        while ros.poll() is None:
            children.alive(['sensors'])
            if time.monotonic()-started > 910: raise RuntimeError('Host session deadline')
            time.sleep(.1)
        if ros.returncode: raise RuntimeError('ROS task failed; see ros/summary.json')
    except (Exception, KeyboardInterrupt) as exc:
        error = f'{type(exc).__name__}: {exc}'
    finally:
        children.closing = True
        # A docker CLI signal alone cannot stop its exec process. Ask the owned
        # in-container process group via a PID file if it has not exited yet.
        if 'ros' in children.items and children.items['ros'][0].poll() is None:
            pid_file = container_path(args.output/'ros/owner.json')
            script = ('import json,os,signal,sys; from pathlib import Path; p=Path(sys.argv[1]); '
                'v=json.loads(p.read_text()) if p.is_file() else {}; '
                'assert not v or v.get("task_token")==int(sys.argv[2]); '
                'os.kill(v["pid"],signal.SIGINT) if v else None')
            try:
                subprocess.run(['docker','exec','apexnav-jazzy-egl','/opt/apexnav_venv/bin/python',
                    '-c',script,str(pid_file),str(token)],timeout=5,check=False)
                children.items['ros'][0].wait(timeout=20)
            except (subprocess.TimeoutExpired, OSError) as exc:
                error = (error or '')+'; container cleanup: '+str(exc)
        children.stop('ros',timeout=2)
        children.stop('sensors',timeout=12)
        report = dict(error=error, seconds=time.monotonic()-started, children=children.exits,
            ros=read_json(args.output/'ros/summary.json'),
            laser_stop=None if args.rgbd_only else read_json(args.output/'sensors/laser-stop.json'))
        (args.output/'session.json').write_text(json.dumps(report,indent=2)+'\n')
        for sig, handler in old.items(): signal.signal(sig,handler)
        lock.close()
    if args.ffmpeg and (args.output/'sensors/frames/0000.npz').exists():
        with (args.output/'export.log').open('w') as log:
            subprocess.run(module('recording_export','--source',args.output/'sensors',
                '--output',args.output/'view','--ffmpeg',args.ffmpeg),stdout=log,stderr=log,timeout=300)
    print(json.dumps(report),flush=True)
    return 0 if error is None else 1


def main(argv=None):
    args = arguments(argv)
    if not args.execute:
        print(json.dumps(dict(mode='preview',starts_motion=False,opens_device=False,limits=args.limits,control_mode=args.control_mode,
            navigation_style=args.navigation_style,
            **tolerance_config(args.tolerance_profile,args.rgbd_only,args.soft_inflation,args.soft_radius_m,args.strict_inflation),
            workflow=('RGB-D occupancy, turn and replan, camera-only perception' if args.rgbd_only else
                      'shared ObjectNav FSM, front150 collision checks, RGB-D target perception'),
            localization_source=args.localization_source,scene_policy=args.scene_policy,
            map_interval_ms=args.map_interval_ms, height_policy=args.height_policy, soft_inflation=args.soft_inflation,
            body_planning=args.body_planning, blind_zone_free=args.blind_zone_free, supervised_retreat=args.supervised_retreat,
            **body_config(args), planar_depth=args.planar_depth, near_free_m=args.near_free_m,
            unknown_pivot=args.unknown_pivot, planar_odometry=args.planar_odometry,
            directional_replan=args.directional_replan, frontier_progress_s=args.frontier_progress_s, isolated_residuals=args.isolated_residuals,
            async_mapping=args.async_mapping, async_can_receive=args.async_can_receive,
            horizontal_range_m=args.horizontal_range_m, independent_target_range=args.independent_target_range,
            flat_room=args.flat_room, visited_radius_m=args.visited_radius_m, recovery_seconds=args.recovery_seconds,
            ground_free=args.ground_free, measured_approach=args.measured_approach,
            odom_max_age_ms=args.odom_max_age_ms,
            visual_recovery=args.visual_recovery, robust_visual=args.robust_visual, rgbd_interval_ms=args.rgbd_interval_ms,
            occupancy_source=args.occupancy_source, rgbd_assist=args.rgbd_assist, rgbd_only=args.rgbd_only,
            collision_source='rgbd-grid' if args.rgbd_only else 'lidar-plane',
            retains=['RGB-D frames/video','occupancy snapshots','trajectory','decisions','CAN receipts']),ensure_ascii=False))
        return 0
    if args.ros_child:
        # Host cleanup addresses this one coordinator; it owns all child groups.
        (args.output/'ros').mkdir(exist_ok=True)
        (args.output/'ros/owner.json').write_text(json.dumps(dict(pid=os.getpid(),task_token=args.task_token)))
        return ros_run(args)
    return host_run(args)


if __name__ == '__main__': raise SystemExit(main())
