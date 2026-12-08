"""Collision snapshots with synthetic HTTP/pose data; no devices or sockets."""
import io
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from real_world_test_example.action_sensors import ActionSensors
from real_world_test_example.laser_self_mask import LaserSelfMask
from tests.unit.test_environment_pose import pose
from tests.unit.test_record_static_sensors import fixture


class ActionSensorTests(unittest.TestCase):
    def test_explicit_side_and_rear_support_regions_preserve_front_and_far_returns(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'mask.json';mount=dict(translation_m=[.15,.035,.25],yaw_rad=0.)
            data=dict(user_confirmed_supports=True,support_region_mode='bounded_side_bands',
                max_support_range_mm=300,rear_support_radius_mm=400,
                laser_mount_sha256=hashlib.sha256(json.dumps(mount,sort_keys=True).encode()).hexdigest(),
                source_scan_sha256='fixture',source='user confirmed rear and side supports',
                beam_bands_mm=[[62,87,20,300],[608,654,20,300]])
            path.write_text(json.dumps(data));mask=LaserSelfMask(path,mount)
            ranges=np.full(682,1000);ranges[87]=142;ranges[0]=400;ranges[340]=100
            self.assertEqual(np.flatnonzero(mask.excluded(ranges)).tolist(),[0,87])
            ranges[0]=401;ranges[87]=301
            self.assertFalse(mask.excluded(ranges).any())
            self.assertGreater(mask.left_extent_m,.43)
            self.assertGreater(mask.right_extent_m,.36)
            for bad in (dict(rear_support_radius_mm=401),dict(beam_bands_mm=[[340,345,20,300]]),
                        dict(support_region_mode='implicit'),dict(beam_bands_mm=[[62,87,20,500]])):
                path.write_text(json.dumps(dict(data,**bad)))
                with self.assertRaises(ValueError):LaserSelfMask(path,mount)

    def test_extended_side_support_mask_expands_only_its_body_side(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'mask.json';mount=dict(translation_m=[.15,.035,.25],yaw_rad=0.)
            data=dict(user_confirmed_supports=True,max_support_range_mm=300,
                laser_mount_sha256=hashlib.sha256(json.dumps(mount,sort_keys=True).encode()).hexdigest(),
                source_scan_sha256='fixture',source='confirmed support edge',beam_windows_mm=[[608,220,280]])
            path.write_text(json.dumps(data));mask=LaserSelfMask(path,mount)
            self.assertGreater(mask.left_extent_m,.30);self.assertEqual(mask.right_extent_m,.208)
            ranges=np.full(682,1000);ranges[608]=250;self.assertTrue(mask.excluded(ranges)[608])
            ranges[608]=500;self.assertFalse(mask.excluded(ranges)[608])
            data['beam_windows_mm']=[[340,220,280]];path.write_text(json.dumps(data))
            with self.assertRaises(ValueError):LaserSelfMask(path,mount)

    def test_laser_plane_worker_has_no_camera_dependency(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)
            (path/'laser-mount.json').write_text(json.dumps(dict(translation_m=[.15,0,.25],yaw_rad=0)))
            rows=fixture(); row=rows[1]; row.update(receive_wall_s=1000.,receive_monotonic_s=100.)
            row['ranges_mm']=[2000]*682
            (path/'laser-scan.json').write_text(json.dumps(dict(metadata=rows[0],scan=row,
                pose=pose(sequence=row['index']),session_id='laser')))
            receiver=Mock(session='laser',status=pose())
            with patch('real_world_test_example.action_sensors.EnvironmentReceiver',return_value=receiver):
                sensors=ActionSensors(path,None,collision_source='lidar-plane',padding=.08,initial_clearance=.4)
            sensors.quit=Mock(); sensors.quit.is_set.side_effect=[False,True]
            with patch('time.time',return_value=1000.05), patch('time.monotonic',return_value=100.05), patch(
                    'real_world_test_example.action_sensors.urlopen',side_effect=AssertionError('camera opened')) as camera:
                sensors._run()
                self.assertIsNone(sensors.error)
                sensors.check(pose(),(30,0))
            camera.assert_not_called()
            self.assertIsNone(sensors.scene.frame_stamp)

    def test_support_exclusion_preserves_external_and_front_returns(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'mask.json'; mount=dict(translation_m=[.15,0,.25],yaw_rad=0)
            data=dict(user_confirmed_supports=True,laser_mount_sha256=hashlib.sha256(json.dumps(mount,sort_keys=True).encode()).hexdigest(),
                source_scan_sha256='fixture',source='confirmed synthetic side supports',beam_windows_mm=[[70,130,170],[620,60,100]])
            path.write_text(json.dumps(data)); mask=LaserSelfMask(path,mount)
            ranges=np.full(682,1000); ranges[70]=150; ranges[620]=80; ranges[340]=80
            excluded=mask.excluded(ranges)
            self.assertEqual(np.flatnonzero(excluded).tolist(),[70,620])
            ranges[70]=300; self.assertFalse(mask.excluded(ranges)[70])
            for bad in [[[340,20,80]],[[70,130,220]],[[70,20,170]]]:
                data['beam_windows_mm']=bad; path.write_text(json.dumps(data))
                with self.assertRaises(ValueError):LaserSelfMask(path,mount)
            data['beam_windows_mm']=[[70,130,170]]; path.write_text(json.dumps(data))
            with self.assertRaises(ValueError):LaserSelfMask(path,dict(mount,yaw_rad=.1))

    def test_diagnostic_mount_requires_honest_error_margin(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp); mount=path/'mount.json'
            mount.write_text(json.dumps(dict(parent_frame='base_link',child_frame='camera_color_optical_frame',
                translation_m=[-.15,0,.76],quaternion_xyzw=[-.5,.5,-.5,.5],diagnostic_only=True,source='fixture')))
            with self.assertRaisesRegex(ValueError,'20 cm'):
                ActionSensors(path,mount,allow_diagnostic=True,padding=.1)

    def exercise(self, changed_session=False):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp); mount=path/'mount.json'
            mount.write_text(json.dumps(dict(parent_frame='base_link',child_frame='camera_color_optical_frame',
                translation_m=[0,0,.76],quaternion_xyzw=[-.5,.5,-.5,.5],diagnostic_only=False,source='fixture')))
            (path/'laser-mount.json').write_text(json.dumps(dict(translation_m=[.15,0,.25],yaw_rad=0)))
            rows=fixture(); row=rows[1]; row.update(receive_wall_s=1000.,receive_monotonic_s=100.)
            row['ranges_mm']=[0]*682; row['ranges_mm'][340]=100  # Near return must survive collision filtering.
            (path/'laser-scan.json').write_text(json.dumps(dict(metadata=rows[0],scan=row,pose=pose(sequence=row['index']),session_id='laser')))
            receiver=Mock(session='laser',status=pose())
            receiver.sample.side_effect=[(1000.,0,0,0,0,0),LookupError('future exposure'),
                                         (1000.05,0,0,0,0,0),(1000.,0,0,0,0,0)]
            def payload(number,stamp,session='camera'):
                b=io.BytesIO(); np.savez(b,schema_version=2,clock_domain='global_time',session_id=session,
                    rgb=np.zeros((10,10,3),np.uint8),depth=np.ones((10,10),np.float32),
                    intrinsic=np.array([[10,0,5],[0,10,5],[0,0,1.]]),distortion=np.zeros(5),
                    rgb_stamp=stamp,depth_stamp=stamp,frame_number=number)
                reply=Mock(); reply.__enter__=Mock(return_value=reply); reply.__exit__=Mock(return_value=False)
                reply.read.return_value=b.getvalue(); return reply
            with patch('real_world_test_example.action_sensors.EnvironmentReceiver',return_value=receiver):
                sensors=ActionSensors(path,mount)
            sensors.quit=Mock(); sensors.quit.is_set.side_effect=[False,False,True]
            with patch('time.time',return_value=1000.05), patch('time.monotonic',return_value=100.05), patch('real_world_test_example.action_sensors.urlopen',
                    side_effect=[payload(1,1000.),payload(2,1000.03,'changed' if changed_session else 'camera')]):
                sensors._run()
            if changed_session:
                self.assertIn('session changed',sensors.error)
                with self.assertRaises(RuntimeError):sensors.pose()
            else:
                self.assertIsNone(sensors.error)
                self.assertEqual(sensors.scene.frame_stamp,1000.)  # Retained first exposure, no starvation/extrapolation.
                self.assertIn((5,0),sensors.scene.obstacles)  # 0.15 m mount + 0.10 m raw return.

    def test_pending_exposure_and_close_laser_returns(self):self.exercise()
    def test_camera_session_change_latches_failure(self):self.exercise(True)
