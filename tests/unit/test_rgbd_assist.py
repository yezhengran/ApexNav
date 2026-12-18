"""Independent visual motion, bounded fusion and map/odometry separation. No hardware."""
import io
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
from contextlib import redirect_stdout
from unittest import TestCase
from unittest.mock import patch

import numpy as np

from real_world_test_example import navigation_session
from real_world_test_example.probe_sensors import ProbeSensors
from real_world_test_example.rgbd_assist import CameraMotion, SparsePoseAssist, VisualMotion
from real_world_test_example.rgbd_odometry import extrinsic, RgbdRejected
from tests.unit.test_rgbd_navigation import feature_pair, frame, mount
from tests.unit.test_record_static_sensors import encode, fixture


def laser(t, x=0., yaw=0., samples=22):
    return dict(source='lidar', state='tracking', matched=True, scan_profile='front150',
        receive_wall_s=t, xy_m=[x, 0.], yaw_rad=yaw, surface_samples=dict(five_beam=samples),
        drive_axle_offset_m=[.13, 0.])


def motion(start=1., end=1.2, x=.01, yaw=.01):
    return VisualMotion(start, end, (x, 0.), yaw, 120)


class TestMotionAid(TestCase):
    def test_projected_scene_recovers_body_turn_with_offset_camera(self):
        ex = extrinsic(mount())
        angle = .025
        body = np.eye(4)
        c, s = math.cos(angle), math.sin(angle)
        body[:2, :2] = [[c, -s], [s, c]]
        body[0, 3] = .005
        a, b = feature_pair(np.linalg.inv(ex) @ body @ ex)
        a.frame, b.frame = frame(), frame(2, 100.2)
        with patch('real_world_test_example.rgbd_assist.Features', side_effect=[a, b]):
            estimator = CameraMotion(mount())
            self.assertIsNone(estimator.update(a.frame))
            result = estimator.update(b.frame)
        np.testing.assert_allclose(result.xy, [.005, 0.], atol=1e-5)
        self.assertAlmostEqual(result.yaw, angle, places=5)

    def test_texture_failure_session_change_gap_and_tilt_rejected(self):
        for second in (frame(2, 100.2, 'changed'), frame(2, 100.7), frame(1, 100.2), frame(2, 100.2)):
            a, b = feature_pair(np.eye(4))
            a.frame, b.frame = frame(), second
            delta = np.eye(4)
            delta[1, 3] = .1  # optical Y is vertical in this fixture
            with patch('real_world_test_example.rgbd_assist.Features', side_effect=[a,b,RgbdRejected()]), \
                 patch('real_world_test_example.rgbd_assist.register_features', return_value=(delta,{})) as match:
                estimator = CameraMotion(mount())
                self.assertIsNone(estimator.update(a.frame))
                self.assertIsNone(estimator.update(b.frame))
                self.assertEqual(match.call_count, int(second == frame(2, 100.2)))
                self.assertIsNone(estimator.update(frame(3,100.4)))
                self.assertIsNone(estimator.previous)

    def test_bounded_one_time_update_without_modifying_raw_laser(self):
        fusion = SparsePoseAssist()
        fusion.update(laser(1.), None)
        raw = laser(1.2)
        result = fusion.update(raw, motion())
        self.assertEqual(raw['xy_m'], [0.,0.])
        self.assertEqual(result['source'], 'lidar')
        self.assertAlmostEqual(result['xy_m'][0], .003)
        self.assertAlmostEqual(result['yaw_rad'], .003)
        self.assertAlmostEqual(result['drive_axle_world_xy_m'][1], .13*math.sin(.003))
        repeated = fusion.update(laser(1.3), motion())
        self.assertIsNone(repeated['rgbd_assist'])
        self.assertAlmostEqual(repeated['yaw_rad'], .003)
        self.assertIsNone(fusion.update(laser(1.4), motion(1.1,1.4))['rgbd_assist'])

    def test_dense_laser_and_bad_or_unbracketed_vision_leave_pose_alone(self):
        for sample in (None, motion(.9), motion(end=1.3), motion(x=float('nan')),
                       motion(x=.04), motion(yaw=-.1), VisualMotion(1.,1.2,(0.,0.),0.,12), motion()):
            for count in (48,22):
                if count < 48 and sample == motion(): continue
                f = SparsePoseAssist()
                f.update(laser(1., samples=count),None)
                out = f.update(laser(1.2, samples=count), sample)
                self.assertIsNone(out['rgbd_assist'])
                self.assertEqual(out['xy_m'], [0.,0.])
                self.assertEqual(out['yaw_rad'], 0.)

    def test_uses_exposure_interval_in_body_frame_and_unwrapped_yaw(self):
        f = SparsePoseAssist()
        f.update(laser(1.,yaw=2.5*math.pi),None)
        f.update(laser(1.2,x=.01,yaw=2.5*math.pi),None)
        sample = VisualMotion(1.1,1.3,(.01,-.01),0.,100)
        out = f.update(laser(1.4,x=.02,yaw=2.5*math.pi),sample)
        np.testing.assert_allclose(out['xy_m'],[.02,.003],atol=1e-9)
        self.assertAlmostEqual(out['yaw_rad'],2.5*math.pi)

    def test_stale_vision_and_invalid_laser_never_generate_new_motion(self):
        f = SparsePoseAssist()
        for t in (1.,1.2,1.4): f.update(laser(t),None)
        self.assertIsNone(f.update(laser(1.6),motion())['rgbd_assist'])
        for pose in (laser(2.),dict(laser(1.7),matched=False),dict(laser(1.7),source='rgbd')):
            with self.assertRaises(ValueError):f.update(pose,motion(1.5,1.7))

    def test_total_and_per_update_corrections_stay_bounded(self):
        f = SparsePoseAssist()
        f.update(laser(1.),None)
        for i in range(40):
            a,b=1.+i*.2,1.+(i+1)*.2
            out=f.update(laser(b), motion(a,b,.028,.025))
            self.assertLessEqual(out['xy_m'][0],.04)
            self.assertLessEqual(out['yaw_rad'],math.radians(2))
            self.assertLessEqual(out['rgbd_assist']['correction_xy_yaw'][0],.0040001)

    def test_map_and_assistance_independently_selectable_in_preview(self):
        for source in ('laser_front150','rgbd'):
            for assisted in (False,True):
                flags=['--occupancy-source',source]+(['--rgbd-assist'] if assisted else [])
                with redirect_stdout(io.StringIO()) as out, patch.object(navigation_session.subprocess,'Popen') as launch:
                    navigation_session.main(flags)
                launch.assert_not_called()
                data=json.loads(out.getvalue())
                self.assertEqual(data['occupancy_source'],source)
                self.assertEqual(data['rgbd_assist'],assisted)
                expected='rgbd-grid' if source=='rgbd' and not assisted else 'lidar-plane'
                self.assertEqual(data['collision_source'],expected)
                self.assertFalse(data['opens_device'])

    def test_recorder_keeps_raw_registration_separate_from_shared_body_history(self):
        rows = fixture()
        class SyntheticTracker:
            error = None
            tracker = SimpleNamespace(metadata=rows[0])
            def __init__(self): self.records = []
            def feed(self, line):
                row = json.loads(line)
                if row['type']=='scan':
                    self.records.append(dict(sequence=row['index'], coordinate_frame='laser_unaligned',
                        xy_m=[0.,0.], yaw_rad=0., matched=bool(row['index']),
                        receive_wall_s=row['receive_wall_s'], receive_monotonic_s=row['receive_monotonic_s'],
                        surface_samples=dict(five_beam=22)))
            def finish(self): pass
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            session = ProbeSensors(output, scan_profile='front150', assist_mount=mount())
            session.latest_motion = motion(1000.,1000.2)
            session.laser_started_wall = 999.
            session.laser = SimpleNamespace(stdout=io.BytesIO(encode(rows)))
            with patch('real_world_test_example.probe_sensors.LiveLaserStream',return_value=SyntheticTracker()), \
                 patch('real_world_test_example.probe_sensors.time.time',return_value=1006.):
                session._record_laser()
            self.assertIsNone(session.laser_error)
            self.assertEqual(len(session.poses),50)
            self.assertTrue(all(row['yaw_rad']==0 and 'rgbd_assist' not in row for row in session.poses))
            self.assertEqual([r['sequence'] for r in session.base_poses if r['rgbd_assist']], [2])
            data = json.loads((output/'laser-scan.json').read_text())
            self.assertEqual(data['pose'],data['history'][-1])
            self.assertAlmostEqual(data['pose']['yaw_rad'],.003)
            self.assertEqual(data['pose']['lidar_xy_yaw'][2],0.)
