"""No devices. Verify the camera-only path separately from laser profiles."""
import contextlib
import io
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

from real_world_test_example import navigation_session as session
from real_world_test_example.action_execution import CollisionBlocked, StopProbe, PoseTimingError
from real_world_test_example.action_executor_node import arguments
from real_world_test_example.continuous_control import Follower
from real_world_test_example.probe_sensors import ProbeSensors
from real_world_test_example.rgbd_grid_navigation import GridSensors, INFLATION
from real_world_test_example.sensor_geometry import CameraMount


def visual(now,wall):
    return dict(source='rgbd',scan_profile='rgbd_grid',matched=True,session_id='camera',
        coordinate_frame='world',state='tracking',localization_mode='rgbd_direct',adaptive_visual=True,
        sequence=2,xy_m=[0.,0.],yaw_rad=0.,exposure_monotonic_s=now,exposure_wall_s=wall,
        collision_stamp_s=wall,drive_axle_offset_m=[.13,0.])


class GridMode(unittest.TestCase):
    def test_camera_only_pipeline_and_legacy_switch(self):
        a=session.arguments(['--rgbd-only','--calibration','mount.json','--output','test'])
        self.assertTrue(a.ground_free and a.measured_approach)
        cmd=session.acquisition_command(a)
        self.assertIn('real_world_test_example.rgbd_grid_navigation',cmd)
        self.assertFalse(any('laser' in s or 'lidar' in s for s in cmd))
        self.assertAlmostEqual(INFLATION,.515)
        old=session.arguments(['--no-rgbd-only','--output','test'])
        self.assertIn('real_world_test_example.lidar_navigation',session.acquisition_command(old))
        for flags in (['--laser-self-mask','old'],['--localization-source','lidar'],['--rgbd-assist']):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                session.arguments(['--rgbd-only',*flags])
        flags=['--collision-source','rgbd-grid','--scan-profile','rgbd_grid','--continuous',
               '--navigation-session','--smooth-tracking','--motion-profile','navigation',
               '--localization-source','rgbd','--initial-clearance-m','.4','--padding','.08',
               '--defer-can-until-hold','--dynamic-obstacles']
        self.assertEqual(arguments(flags).continuous_padding,.08)
        for extra in (['--laser-self-mask','old'],['--padding','.02'],['--scan-profile','front150']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                arguments(flags+extra)

    def test_probe_never_starts_or_requires_laser(self):
        with tempfile.TemporaryDirectory() as tmp,patch('subprocess.Popen') as launch:
            mount=CameraMount(np.array([-.15,0,.76]),np.array([0.,0.,0.,1.]),True)
            probe=ProbeSensors(Path(tmp),scan_profile='rgbd_grid',navigation=True,select_frames=True,
                               visual_mount=mount)
            self.assertIsNone(probe.laser_mount)
            with self.assertRaises(RuntimeError):probe.start_laser()
            p=visual(time.monotonic(),time.time())
            probe.visual.update=Mock(return_value=p)
            probe._record_visual_pose({'frame_number':1})
            self.assertEqual(probe.base_poses[0]['scan_profile'],'rgbd_grid')
            self.assertFalse((Path(tmp)/'laser-mount.json').exists())
            launch.assert_not_called()

    def test_fresh_grid_gates_commands_even_when_pose_is_fresh(self):
        p=visual(100.,200.)
        follower=Follower(42,p,100.,grid_only=True)
        route=dict(token=42,id=1,frame='world',mode=1,points=[(0.,0.),(1.,0.)],
                   heading=0.,rotation=0.,stamp_ns=200020000000)
        self.assertGreater(follower.command(route,p,100.02,route['stamp_ns'],route['stamp_ns'])[0],0)
        p['collision_stamp_s']=199.6
        with self.assertRaises(PoseTimingError):follower.command(route,p,100.04,200040000000,200040000000)
        with self.assertRaises(StopProbe):Follower(42,p,100.)
        with self.assertRaises(StopProbe):Follower(42,dict(p,scan_profile='front150'),100.,grid_only=True)

    def test_footprint_unknown_seed_and_rotation(self):
        sensors=GridSensors('/tmp')
        sensors.node=Mock()
        sensors.node.count_publishers.return_value=1
        data=np.full((400,400),-1,dtype=np.int8)
        sensors.current=dict(grid=data,stamp_ns=time.time_ns())
        p=visual(time.monotonic(),time.time())
        sensors.check(p,(0,0))
        self.assertTrue(sensors.checked_continuous_command(p,(30,0)))
        with self.assertRaises(CollisionBlocked): sensors.check(dict(p,xy_m=[1.,0.]),(30,0))
        data[200,205]=100
        with self.assertRaises(CollisionBlocked): sensors.check(p,(30,0))
        data[:]=0
        a=sensors.swept_cells(p,(0,100),.6)-sensors.footprint(0.,0.,0.)
        self.assertTrue(a)
        x,y=next(iter(a))
        data[y+200,x+200]=100
        sensors.check(p,(0,0))
        with self.assertRaises(CollisionBlocked): sensors.check(p,(0,100))
        sensors.current['stamp_ns']-=500000000
        with self.assertRaises(StopProbe):sensors.check(p,(0,0))
        sensors.node.count_publishers.return_value=2
        with self.assertRaises(StopProbe):sensors.grid()
