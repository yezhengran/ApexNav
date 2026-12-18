"""Synthetic frame selection and observation-based clearing, no devices."""
import contextlib
import copy
import io
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from real_world_test_example import navigation_session as session
from real_world_test_example.action_execution import LaserPlane, ObservedFloor
from real_world_test_example.action_executor_node import arguments
from real_world_test_example.laser_registration import LocalizationRejected
from real_world_test_example.laser_tracking import LiveLaserStream
from real_world_test_example.rgbd_odometry import RgbdOdometry, RgbdRejected, InsufficientView
from real_world_test_example.sensor_node import mapping_depth
from tests.unit.test_laser_sector import MOUNT, room_scan
from tests.unit.test_record_static_sensors import fixture, encode


class DynamicSceneTests(unittest.TestCase):
    def test_adaptive_profile_and_baseline(self):
        mask = SimpleNamespace(left_extent_m=.435,right_extent_m=.365)
        self.assertAlmostEqual(session.planning_radius(mask,session.arguments([])),.475)
        classic = session.arguments(['--scene-policy','classic'])
        self.assertAlmostEqual(session.planning_radius(mask,classic),.515)
        self.assertEqual(session.arguments(['--navigation-style','classic']).scene_policy,'classic')
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            session.arguments(['--control-mode','discrete','--scene-policy','adaptive'])
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            arguments(['--dynamic-obstacles'])

    def test_far_depth_has_distinct_code_only_for_new_mapper(self):
        values=np.array([np.nan,np.inf,0.,.149,.5,4.9,4.91,7.2,8.,8.1])
        old, new=mapping_depth(values),mapping_depth(values,True)
        self.assertTrue((old[6:]==0).all())
        np.testing.assert_array_equal(new[:6],old[:6])
        self.assertTrue((new[:4]==0).all())
        self.assertTrue((new[6:9]==65535).all())
        self.assertEqual(new[9],0)

    def test_only_repeated_unobstructed_rays_clear_a_laser_cell(self):
        scene = LaserPlane(dynamic_obstacles=True)
        cell=(10,0)
        scene.obstacles={cell}
        clone=copy.copy(scene)
        far=np.array([[1.5,0.]])
        for n in range(4): clone._check_departures({cell},far,n*.11)
        self.assertIn(cell,clone.obstacles)
        clone._check_departures(set(),far,.45)
        for n in range(4): clone._check_departures({cell},far,.56+n*.11)
        clone._check_departures({cell},np.array([[.56,.02]]),1.)
        self.assertIn(cell,clone.obstacles)
        for n in range(5): clone._check_departures({cell},far,1.1+n*.11)
        self.assertNotIn(cell,clone.obstacles)
        self.assertIn(cell,scene.obstacles)
        self.assertFalse(scene.clear_evidence)

    def test_laser_plane_real_scan_history(self):
        angles=np.linspace(-1.,1.,682)
        mount=dict(yaw_rad=0.,translation_m=[0.,0.,.25])
        for adaptive in (False,True):
            grid=LaserPlane(dynamic_obstacles=adaptive)
            for n in range(8):
                grid.update_scan(np.full(682,1.5 if n else .5),angles,np.ones(682,bool),
                                 mount,dict(xy_m=[0.,0.],yaw_rad=0.),1.+.105*n)
            self.assertEqual((9,0) in grid.obstacles,not adaptive)
            self.assertTrue(any(x>=29 for x,y in grid.obstacles))

    def test_fast_cells_preserve_both_signed_coordinates(self):
        plane=LaserPlane(dynamic_obstacles=True)
        points=np.random.default_rng(7).uniform(-4.,4.,(9000,2))
        for a in (points,np.empty((0,2)),points[::3],np.array([[1.,-1.],[-1.,1.]])):
            self.assertEqual(plane.cells(a),ObservedFloor.cells(plane,a))
        wide = np.array([[2**32, -.05], [0., 0.]])
        self.assertEqual(plane.cells(wide), ObservedFloor.cells(plane, wide))

    def test_batch_sweep_matches_original_grid_at_boundaries_and_offsets(self):
        plane = LaserPlane(dynamic_obstacles=True, left_extent=.435, right_extent=.365)
        for margin in (.04, .08):
            plane.padding = margin
            for angle in (0., math.pi/2, -.765, math.pi):
                p = dict(xy_m=[-.1, .05], yaw_rad=angle, drive_axle_offset_m=[.13, 0.])
                for v, w in ((0, 0), (30, 0), (0, -100), (30, 60), (0, 50)):
                    captured = []
                    original = plane._footprints
                    with patch.object(plane, '_footprints', side_effect=lambda poses: captured.extend(poses) or original(poses)):
                        actual = plane.swept_cells(p, (v,w), .6)
                    self.assertEqual(len(captured), 13)
                    old = set()
                    for x,y,theta in captured:
                        xx, yy = np.meshgrid(np.linspace(-.21375-margin, .21375+margin, 29),
                                             np.linspace(-.365-margin, .435+margin, 29))
                        c,s = math.cos(theta),math.sin(theta)
                        coords = np.column_stack((x+c*xx.ravel()-s*yy.ravel(), y+s*xx.ravel()+c*yy.ravel()))
                        old.update(ObservedFloor.cells(plane, coords))
                    self.assertEqual(actual, old)

    def stream(self):
        meta=fixture()[0]
        self.now=100.
        s=LiveLaserStream(clock=lambda:self.now,scan_count=9000,keyframes=True,max_keyframe_scans=10,
            adaptive_keyframes=True,scan_profile='front150',registration_profile='front150_navigation',
            laser_mount=MOUNT,select_frames=True)
        s.feed(encode([meta]))
        return s

    def feed(self,s,i,close=False,sparse=False):
        meta=fixture()[0]
        values=room_scan(meta)
        if close: values[220:350]=[410]*130
        if sparse: values=[5000]*682
        row=dict(fixture()[i+1],ranges_mm=values)
        self.now=row['receive_monotonic_s']
        s.feed(encode([row]))

    def test_laser_skip_does_not_publish_pose_or_skip_transport_validation(self):
        for reason in ('close','sparse'):
            s=self.stream()
            self.feed(s,0);self.feed(s,1)
            self.feed(s,2,**{reason:True})
            self.assertTrue(s.pending)
            self.assertEqual([r['sequence'] for r in s.records],[0,1])
            self.feed(s,3)
            self.assertFalse(s.pending)
            self.assertEqual([r['sequence'] for r in s.records],[0,1,3])
            self.assertEqual(s.records[-1]['receive_monotonic_s'],100.3)
        for index in (2,3):
            s=self.stream();self.feed(s,0);self.feed(s,1,close=True)
            with self.assertRaises(LocalizationRejected): self.feed(s,index,close=True)
            with self.assertRaises(LocalizationRejected): self.feed(s,index+1)

    def camera(self):
        return RgbdOdometry(SimpleNamespace(quaternion=[0.,0.,0.,1.],translation=[0.,0.,.76]),
                            select_frames=True)

    def visual(self,od,i,metres=1.,session='cam'):
        stamp=10+i*.05
        return od.update(dict(depth_stamp=stamp,depth=np.full((72,128),metres),
                              session_id=session,frame_number=i),stamp+.03,stamp+.03)

    def test_only_selected_camera_exposures_make_poses(self):
        od=self.camera()
        with (patch('real_world_test_example.rgbd_odometry.Features',return_value=object()),
              patch('real_world_test_example.rgbd_odometry.register_features',return_value=(np.eye(4),{})) as fit):
            self.visual(od,0)
            self.assertIsNone(self.visual(od,1))
            self.assertEqual(od.skip_reason,'cadence')
            good=self.visual(od,2)
            self.assertEqual(good['sequence'],2)
            self.assertIsNone(self.visual(od,4,.5))
            self.assertEqual(od.skip_reason,'near_occlusion')
            self.assertEqual(od.last['frame_number'],2)
            self.assertEqual(self.visual(od,6)['sequence'],3)
            self.assertEqual(fit.call_count,2)
            with self.assertRaises(RgbdRejected):self.visual(od,7,session='other')

    def test_visual_wait_is_bounded_and_inconsistency_latches(self):
        with patch('real_world_test_example.rgbd_odometry.Features',return_value=object()):
            od=self.camera();self.visual(od,0)
            for i in (2,4,6): self.assertIsNone(self.visual(od,i,.5))
            with self.assertRaises(RgbdRejected):self.visual(od,8,.5)
            with self.assertRaises(RgbdRejected):self.visual(od,9)
            od=self.camera();self.visual(od,0)
            with patch('real_world_test_example.rgbd_odometry.register_features',
                       side_effect=[InsufficientView('low support'),RgbdRejected('motion jump')]):
                self.assertIsNone(self.visual(od,2))
                with self.assertRaisesRegex(RgbdRejected,'motion jump'):self.visual(od,4)
                with self.assertRaisesRegex(RgbdRejected,'latched'):self.visual(od,6)
