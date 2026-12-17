"""No devices, CAN, ROS or network. Direct RGB-D and raw scan contracts."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from real_world_test_example import navigation_session, action_executor_node, sensor_node
from real_world_test_example.action_execution import PoseTimingError, StopProbe, validate_pose
from real_world_test_example.action_sensors import ActionSensors, VisualScanPairs, visual_scan_pose
from real_world_test_example.continuous_control import Follower
from real_world_test_example.laser_tracking import LiveLaserStream, LaserTracker
from real_world_test_example.laser_registration import LocalizationRejected
from real_world_test_example.probe_sensors import ProbeSensors
from tests.unit.test_laser_sector import MOUNT, room_scan
from tests.unit.test_record_static_sensors import fixture, encode
from tests.unit.test_environment_pose import pose


def visual(t, seq=1):
    return dict(pose(mono=t, wall=t+900, sequence=seq), source='rgbd', session_id='camera',
                localization_mode='rgbd_direct', scan_profile='front150',
                exposure_wall_s=t+900, exposure_monotonic_s=t)


def raw(scan):
    return dict(source='collision_only', state='scanning', session_id='capture',
                metadata=fixture()[0], scan_profile='front150', scan=scan)


class VisualNavigationTests(unittest.TestCase):
    def test_adaptive_defaults_to_rgbd_and_preserves_explicit_profiles(self):
        opts = ['--localization-source','rgbd']
        default = navigation_session.arguments([])
        self.assertEqual((default.localization_source,default.occupancy_source),('rgbd','rgbd'))
        self.assertEqual(default.odom_max_age_ms,400)
        self.assertFalse(default.rgbd_assist)
        self.assertEqual(navigation_session.arguments(['--occupancy-source','rgbd']).localization_source,'rgbd')
        for flags in (['--scene-policy','classic'], ['--control-mode','discrete'],
                      ['--tolerance-profile','strict'], ['--rgbd-assist'], ['--localization-source','lidar']):
            old = navigation_session.arguments(flags)
            self.assertEqual(old.odom_max_age_ms,250)
            self.assertEqual((old.localization_source,old.occupancy_source), ('lidar','laser_front150'))
        lidar = navigation_session.arguments(['--localization-source','lidar','--occupancy-source','rgbd'])
        self.assertEqual((lidar.localization_source,lidar.occupancy_source),('lidar','rgbd'))
        flags = opts+['--occupancy-source','rgbd']
        self.assertEqual(navigation_session.arguments(flags).localization_source, 'rgbd')
        for bad in (opts, flags+['--rgbd-assist'],flags+['--control-mode','discrete'],
                    flags+['--tolerance-profile','strict']):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                navigation_session.arguments(bad)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            action_executor_node.arguments(opts)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            sensor_node.arguments(['--direct-visual','--camera-only'])
        args = action_executor_node.arguments(opts+['--continuous','--navigation-session',
                                                    '--motion-profile','navigation'])
        self.assertEqual((args.collision_source,args.continuous_padding), ('lidar-plane',.04))

    def test_only_smooth_seed_can_supplement_eight_long_anchors(self):
        meta, row, later = fixture()[:3]
        keep = np.zeros(682,bool)
        for start in (158,192,232,285,355,409,485,525):
            keep[start:start+5] = True
        values = np.where(keep,room_scan(meta),4800).tolist()
        def tracker(adaptive):
            return LaserTracker(meta, scan_profile='front150', laser_mount=MOUNT,
                registration_profile='front150_navigation', adaptive_keyframes=adaptive,
                keyframes=True, max_keyframe_scans=10)
        with self.assertRaises(LocalizationRejected):
            tracker(False).update(dict(row,ranges_mm=values),100.)
        t = tracker(True)
        seed = t.update(dict(row,ranges_mm=values),100.)
        self.assertEqual(seed['surface_samples'],dict(five_beam=8,three_beam=16))
        self.assertFalse(seed['matched'])
        with self.assertRaises(LocalizationRejected):
            t.update(dict(later,ranges_mm=values),100.1)
        values[158]=4800
        with self.assertRaises(LocalizationRejected):
            tracker(True).update(dict(row,ranges_mm=values),100.)

    def test_collision_only_preserves_raw_timing_and_never_registers(self):
        meta, first, second = fixture()[:3]
        # Far returns remain visible to the collision layer but cannot seed ICP.
        first = dict(first, ranges_mm=[4800]*682)
        for bad in (dict(second,index=2),dict(second,ranges_mm=[0]*682),
                    dict(second,receive_monotonic_s=99.),dict(second,receive_wall_s=float('nan'))):
            stream = LiveLaserStream(clock=lambda:100.12, scan_count=9000, collision_only=True,
                scan_profile='front150',laser_mount=MOUNT)
            with patch('real_world_test_example.laser_tracking.scan_cloud',side_effect=AssertionError):
                stream.feed(encode([meta,first]))
                self.assertEqual(stream.records,[])
                with self.assertRaises(LocalizationRejected): stream.tracker.sample(100.12)
                with self.assertRaises(LocalizationRejected): stream.feed(encode([bad]))
                with self.assertRaises(LocalizationRejected): stream.feed(encode([second]))

    def test_collision_pair_requires_two_clocks_and_same_sessions(self):
        recent = visual(100.03,2)
        rx = SimpleNamespace(source='rgbd',session='capture',status=recent,history=[visual(99.94),recent])
        data = raw(fixture()[1])
        self.assertIs(visual_scan_pose(data,rx,100.1,1000.1),recent)
        for bad in (dict(data,session_id='wrong'),dict(data,state='stopped'),dict(data,source='lidar')):
            with self.assertRaises(StopProbe): visual_scan_pose(bad,rx,100.1,1000.1)
        for mono,wall in ((100.3,1000.3),(100.1,1000.2),(99.9,999.9)):
            with self.assertRaises(StopProbe): visual_scan_pose(data,rx,mono,wall)
        rx.history[0]['session_id']='other'
        with self.assertRaises(StopProbe): visual_scan_pose(data,rx,100.1,1000.1)
        for miss in (visual(99.9),dict(recent,exposure_monotonic_s=99.9),dict(recent,matched=False)):
            rx.history=[miss]
            self.assertIsNone(visual_scan_pose(data,rx,100.1,1000.1))

    def test_visual_pose_source_expiry_and_session_cannot_be_hidden_by_laser(self):
        p = visual(100.)
        f = Follower(1,p,100.)
        with self.assertRaises(PoseTimingError):
            validate_pose(dict(p,receive_monotonic_s=100.26),100.26)
        for bad in (pose(), dict(p,session_id='other'),dict(p,localization_mode='lidar_rgbd_assist')):
            with self.assertRaises(StopProbe): f.validate(bad,100.01)
        with self.assertRaises(StopProbe):
            f.command(None,p,100.02,1000020000000,0)
        with self.assertRaises(PoseTimingError) as late:
            f.command(None,dict(p,collision_stamp_s=999.8),100.04,1000040000000,0)
        self.assertTrue(late.exception.transient)
        self.assertEqual(f.command(None,dict(p,collision_stamp_s=1000.),100.06,1000060000000,0),(0,0))

    def test_adaptive_visual_400ms_does_not_extend_laser_deadline(self):
        p = dict(visual(100.), adaptive_visual=True)
        validate_pose(p,100.399)
        with self.assertRaises(PoseTimingError):
            validate_pose(p,100.401)
        f = Follower(1,p,100.27)
        with self.assertRaises(PoseTimingError) as late:
            f.command(None,dict(p,collision_stamp_s=1000.),100.32,1000320000000,0)
        self.assertEqual(late.exception.limit_s,.23)

    def test_pairing_retains_preceding_generation_without_retimestamp_or_reuse(self):
        pairs = VisualScanPairs()
        rx = SimpleNamespace(source='rgbd',session='capture',status=visual(99.9),history=[visual(99.9)])
        first, second = map(raw,fixture()[1:3])
        self.assertIsNone(pairs.select(first,rx,-1,100.01,1000.01)[1])
        self.assertIsNone(pairs.select(second,rx,-1,100.11,1000.11)[1])
        rx.status=visual(100.,2)
        rx.history.append(rx.status)
        chosen, at_scan = pairs.select(second,rx,-1,100.13,1000.13)
        self.assertIs(chosen,first)
        self.assertEqual(chosen['scan']['receive_wall_s'],1000.)
        self.assertIs(at_scan,rx.status)
        self.assertIsNone(pairs.select(second,rx,0,100.14,1000.14)[1])
        self.assertIsNone(pairs.select(second,rx,-1,100.26,1000.26)[1])
        with self.assertRaises(StopProbe): pairs.select(first,rx,0,100.18,1000.18)

    def test_camera_and_raw_laser_publish_independent_atomic_snapshots(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)
            with patch('real_world_test_example.rgbd_odometry.RgbdOdometry') as odom:
                probe = ProbeSensors(path,navigation=True,scan_profile='front150',
                    registration_profile='front150_navigation',visual_mount=object())
            now, wall = time.monotonic(),time.time()
            frames = [dict(visual(now-dt,i),exposure_wall_s=wall-dt,matched=i>1)
                      for i,dt in enumerate((.12,.02),1)]
            odom.return_value.update.side_effect = frames
            probe._record_visual_pose({})
            self.assertFalse((path/'environment-pose.json').exists())
            probe._record_visual_pose({})
            scan = dict(fixture()[1],receive_monotonic_s=now-.01,receive_wall_s=wall-.01,
                        ranges_mm=[4800]*682)
            probe.scan_snapshot=dict(raw(scan),session_id=probe.session_id)
            probe._publish_state('scanning')
            self.assertNotIn('pose',json.loads((path/'laser-scan.json').read_text()))
            guard=ActionSensors(path,None,padding=.08,collision_source='lidar-plane',
                initial_clearance=.4,scan_profile='front150',localization_source='rgbd')
            guard.start()
            try:
                deadline=time.monotonic()+.2
                while guard.latest is None and not guard.error and time.monotonic()<deadline:
                    time.sleep(.005)
                self.assertEqual(guard.pose()['source'],'rgbd')
                self.assertEqual(guard.scene.scan_stamp,scan['receive_wall_s'])
                probe._publish_state('error')
                while not guard.error and time.monotonic()<deadline: time.sleep(.005)
                with self.assertRaises(StopProbe): guard.pose()
            finally:
                guard.close()
